// CAMbene post processor: Mach3 (milling, positioned rotary axis).
//
// T.. M6 with G43 H.., the drilling cycles G81 / G83, G64 without a
// tolerance word, a positioned rotary axis with the machine's clamp codes.
// Mach3 shows no (MSG, ..): the message is a plain comment before M0.
// G4 P is written in seconds: check Mach3's setting for the dwell unit.
// See linuxcnc.js for the events.

var description = "Mach3";

var capabilities = {
  manualToolChange: true,
  m6: true,
  lengthOffset: true,
  drillCycles: true,
  arcs: true,
  rigidTapping: false,
  floatingTapping: false,
  rotary: true,
  simultaneous: false,
  maxLineLength: 0,
};

var MAX = 255;

// A comment line: ASCII, cut to the line limit.
function note(text) {
  var s = "(" + ascii(text) + ")";
  if (s.length > MAX) s = s.substring(0, MAX - 1).replace(/[\s)]+$/, "") + ")";
  writeln(s);
}

function onComment(e) {
  if (e.text.indexOf("cam-develop program:") === 0 || e.text.indexOf("CAMbene program:") === 0) note(" " + e.text.replace("LinuxCNC", description) + " ");
  else note(" " + e.text.replace("path blending limited by G64 P", "G64 without tolerance") + " ");
}
function onSection(e) { note(e.raw.slice(1, -1)); }
function onOperation(e) { note(e.raw.slice(1, -1)); }
// Grbl shows (MSG, ..) as a message.
function onMessage(e) { note("MSG, " + e.text); }

function onUnits(e) { writeln(e.raw); }
function onAbsolute(e) { writeln(e.raw); }
// Arc centres incremental, stated.
function onPlane(e) { writeln(e.raw); writeln("G91.1"); }
function onModes(e) { writeln(e.raw); }
function onWorkOffset(e) { writeln(e.raw); }
// G64 has no tolerance word in Mach.
function onBlending(e) { writeln("G64"); }

function onToolChange(e) {
  if (!e.manual) { writeln(e.raw); return; }
  note(e.message);
  writeln("M0");
}
function onLengthOffset(e) { writeln(e.raw); }

function onSpindleSpeed(e) { writeln(e.raw); }
function onSpindle(e) { writeln(e.raw); }
function onDwell(e) { writeln(e.raw); }
function onCoolant(e) { writeln(e.raw); }
function onOverrides(e) { refuse("Mach3: no tapping"); }

// No o-words: the lift itself (its height is above stock and fixtures).
function onSafeLift(e) { writeln("G0 Z" + fixed(e.z, 4)); }

function onRapid(e) { writeln(e.raw); }
function onLinear(e) { writeln(e.raw); }
function onArc(e) { writeln(e.raw); }
function onFeed(e) { writeln(e.raw); }
function onDrill(e) { writeln(e.raw); }
function onCycleOff(e) { writeln(e.raw); }
function onRigidTap(e) { refuse("Mach3: no tapping"); }
function onFeedMode(e) { refuse("Mach3: no 4-axis simultaneous"); }

function onMachineRetract(e) { writeln(e.raw); }
function onRotary(e) { writeln(e.raw); }
function onClamp(e) { writeln(e.raw); }
function onUnclamp(e) { writeln(e.raw); }

function onStop(e) { writeln(e.raw); }
function onEnd(e) { writeln("M30"); }

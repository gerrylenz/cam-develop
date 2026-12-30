// CAMbene post processor: Grbl 1.1 (3-axis milling).
//
// Grbl 1.1 has no tool table and no M6 (a tool change is a stop, M0), no
// canned cycles (holes are written as G0/G1), no G64 and no rotary axis,
// and reads at most 80 bytes a line. See linuxcnc.js for the events.

var description = "Grbl 1.1";

var capabilities = {
  manualToolChange: true,
  m6: false,
  lengthOffset: false,
  drillCycles: false,
  arcs: true,
  rigidTapping: false,
  floatingTapping: false,
  rotary: false,
  simultaneous: false,
  maxLineLength: 79,
};

var MAX = 79;

// A comment line: ASCII, cut to the line limit.
function note(text) {
  var s = "(" + ascii(text) + ")";
  if (s.length > MAX) s = s.substring(0, MAX - 1).replace(/[\s)]+$/, "") + ")";
  writeln(s);
}

function onComment(e) {
  if (e.text.indexOf("cam-develop program:") === 0 || e.text.indexOf("CAMbene program:") === 0) note(" " + e.text.replace("LinuxCNC", description) + " ");
  else note(" " + e.text.replace("path blending limited by G64 P", "no path blending word") + " ");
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
// No path blending word.
function onBlending(e) {}

function onToolChange(e) {
  if (!e.manual) refuse("Grbl 1.1 has no M6");
  note("MSG, " + e.message);
  writeln("M0");
}
function onLengthOffset(e) { refuse("Grbl 1.1 has no G43 H"); }

function onSpindleSpeed(e) { writeln(e.raw); }
function onSpindle(e) { writeln(e.raw); }
function onDwell(e) { writeln(e.raw); }
function onCoolant(e) { writeln(e.raw); }
function onOverrides(e) { refuse("Grbl 1.1: no tapping"); }

// No o-words: the lift itself (its height is above stock and fixtures).
function onSafeLift(e) { writeln("G0 Z" + fixed(e.z, 4)); }

function onRapid(e) { writeln(e.raw); }
function onLinear(e) { writeln(e.raw); }
function onArc(e) { writeln(e.raw); }
function onFeed(e) { writeln(e.raw); }
function onDrill(e) { refuse("Grbl 1.1 has no drilling cycles"); }
function onCycleOff(e) { writeln(e.raw); }
function onRigidTap(e) { refuse("Grbl 1.1: no tapping"); }
function onFeedMode(e) { refuse("Grbl 1.1: no 4-axis simultaneous"); }

function onMachineRetract(e) { writeln(e.raw); }
function onRotary(e) { refuse("Grbl 1.1: no rotary axis"); }
function onClamp(e) { refuse("Grbl 1.1: no rotary axis"); }
function onUnclamp(e) { refuse("Grbl 1.1: no rotary axis"); }

function onStop(e) { writeln(e.raw); }
function onEnd(e) { writeln("M30"); }

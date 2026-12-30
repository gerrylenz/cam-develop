// CAMbene post processor: grblHAL (3-axis milling).
//
// grblHAL changes tools with T.. M6 (the length is measured by the control
// or its tool-change macro, so no G43 H) and has the drilling cycles G81 /
// G83; no G64, no rotary axis here. See linuxcnc.js for the events.

var description = "grblHAL";

var capabilities = {
  manualToolChange: true,
  m6: true,
  lengthOffset: false,
  drillCycles: true,
  arcs: true,
  rigidTapping: false,
  floatingTapping: false,
  rotary: false,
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
  if (!e.manual) { writeln(e.raw); return; }
  note("MSG, " + e.message);
  writeln("M0");
}
function onLengthOffset(e) { refuse("grblHAL has no G43 H"); }

function onSpindleSpeed(e) { writeln(e.raw); }
function onSpindle(e) { writeln(e.raw); }
function onDwell(e) { writeln(e.raw); }
function onCoolant(e) { writeln(e.raw); }
function onOverrides(e) { refuse("grblHAL: no tapping"); }

// No o-words: the lift itself (its height is above stock and fixtures).
function onSafeLift(e) { writeln("G0 Z" + fixed(e.z, 4)); }

function onRapid(e) { writeln(e.raw); }
function onLinear(e) { writeln(e.raw); }
function onArc(e) { writeln(e.raw); }
function onFeed(e) { writeln(e.raw); }
function onDrill(e) { writeln(e.raw); }
function onCycleOff(e) { writeln(e.raw); }
function onRigidTap(e) { refuse("grblHAL: no tapping"); }
function onFeedMode(e) { refuse("grblHAL: no 4-axis simultaneous"); }

function onMachineRetract(e) { writeln(e.raw); }
function onRotary(e) { refuse("grblHAL: no rotary axis"); }
function onClamp(e) { refuse("grblHAL: no rotary axis"); }
function onUnclamp(e) { refuse("grblHAL: no rotary axis"); }

function onStop(e) { writeln(e.raw); }
function onEnd(e) { writeln("M30"); }

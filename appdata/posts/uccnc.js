// CAMbene post processor: UCCNC (CNC Drive; Stepcraft and others;
// milling).
//
// UCCNC reads RS274 G-code close to LinuxCNC; what differs:
// - G4 P is in milliseconds (unless "Measure dwell in seconds" is ticked in
//   the general settings: then use linuxcnc.js's dwell instead);
// - G64 P is a path setting of its own ("unify length"): plain G64, the
//   blending comes from the settings screen;
// - no o-word conditions: the first lift is a plain G0 Z (its height is above
//   stock and fixtures);
// - no (MSG, ..): a tool change by hand is a comment and M0;
// - no G91.1: arc centres I J are from the start point, as UCCNC reads them;
// - one modal word per line and T apart from M6 (lines with several codes
//   have tripped UCCNC);
// - rigid tapping G33.1 Z.. K.. needs a spindle encoder; floating tapping
//   switches the overrides off with M49 and on again with M48.
// M6 calls the profile's M6 macro: check what it does on the machine.
// See linuxcnc.js for the events.

var description = "UCCNC";

var capabilities = {
  manualToolChange: true,
  m6: true,
  lengthOffset: true,
  drillCycles: true,
  arcs: true,
  rigidTapping: true,
  floatingTapping: true,
  rotary: true,
  simultaneous: true,
  dwellMilliseconds: true,
  maxLineLength: 0,
};

// A comment line, ASCII.
function note(text) { writeln("(" + ascii(text) + ")"); }
// Each word of the line on a line of its own; a comment stays with the last.
function apart(e) {
  var raw = e.raw.trim();
  var at = raw.indexOf("(");
  var tail = at < 0 ? "" : " " + raw.substring(at);
  var w = (at < 0 ? raw : raw.substring(0, at)).trim().split(/\s+/);
  for (var i = 0; i < w.length; i++) writeln(w[i] + (i === w.length - 1 ? tail : ""));
}

function onComment(e) {
  if (e.text.indexOf("cam-develop program:") === 0 || e.text.indexOf("CAMbene program:") === 0) note(" " + e.text.replace("LinuxCNC", description) + " ");
  else note(" " + e.text.replace("path blending limited by G64 P", "G64 from the UCCNC settings") + " ");
}
function onSection(e) { note(e.raw.slice(1, -1)); }
function onOperation(e) { note(e.raw.slice(1, -1)); }
function onMessage(e) { note(e.text); }

function onUnits(e) { apart(e); }
function onAbsolute(e) { apart(e); }
function onPlane(e) { apart(e); }
function onModes(e) { apart(e); }
function onWorkOffset(e) { apart(e); }
function onBlending(e) { writeln("G64"); }

function onToolChange(e) {
  if (e.manual) {
    note(e.message);
    writeln("M0");
    return;
  }
  apart(e);
}
function onLengthOffset(e) { writeln(e.raw); }

function onSpindleSpeed(e) { writeln(e.raw); }
function onSpindle(e) { writeln(e.raw); }
function onDwell(e) { writeln("G4 P" + Math.round(e.seconds * 1000)); }
function onCoolant(e) { writeln(e.raw); }
function onOverrides(e) { writeln(e.raw); }

function onSafeLift(e) { writeln("G0 Z" + fixed(e.z, 4)); }

function onRapid(e) { writeln(e.raw); }
function onLinear(e) { writeln(e.raw); }
function onArc(e) { writeln(e.raw); }
function onFeed(e) { writeln(e.raw); }
function onDrill(e) { writeln(e.raw); }
function onCycleOff(e) { writeln(e.raw); }
function onRigidTap(e) { writeln(e.raw); }
function onFeedMode(e) { writeln(e.raw); }

function onMachineRetract(e) { writeln(e.raw); }
function onRotary(e) { writeln(e.raw); }
function onClamp(e) { writeln(e.raw); }
function onUnclamp(e) { writeln(e.raw); }

function onStop(e) { writeln(e.raw); }
function onEnd(e) { writeln("M30"); }

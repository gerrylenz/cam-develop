// cam-develop post processor: LinuxCNC (milling).
//
// The export hands every post script the checked program as events, in
// order; each event carries `raw`, the line(s) of the checked program. That
// program already is LinuxCNC, so this script writes each event as it is.
// It is also the reference for own scripts: every event type is listed.
//
// The output is read back by cam-develop and compared with the checked
// program (moves, cycles, taps, dwells, stops, tool changes, retracts,
// work offset, tool, spindle, coolant, feed). If it does not do the same,
// the export is refused.

var description = "LinuxCNC";

// What the control can do. What is false here is switched off before the
// program is built (drilling cycles, arcs) or refused with the reason.
var capabilities = {
  manualToolChange: true, // stop (M0) with a message
  m6: true,               // T.. M6
  lengthOffset: true,     // G43 H.. after M6
  drillCycles: true,      // G81 / G83
  arcs: true,             // G2 / G3
  rigidTapping: true,     // G33.1 (spindle encoder)
  floatingTapping: true,  // floating holder: M49 .. M48, M4 reversal
  cutterCompensation: true, // G41.1 / G42.1 D[..] for the wear
  rotary: true,           // positioned rotary axis (G0 A..)
  simultaneous: true,     // 4-axis simultaneous (G93 inverse time)
  maxLineLength: 0,       // 0: no limit
  workOffsets: 9,         // G54 .. G59, G59.1 .. G59.3 (left out: 6)
};

function out(e) { writeln(e.raw); }

// Notes: comment {text}, section {index, title}, operation {name},
// message {text} (a (MSG, ..) of its own).
function onComment(e) { out(e); }
function onSection(e) { out(e); }
function onOperation(e) { out(e); }
function onMessage(e) { out(e); }
// Modal state: units {unit}, absolute, plane {plane}, modes (G94 G40 G80),
// workOffset {code, index}, blending {tolerance}.
function onUnits(e) { out(e); }
function onAbsolute(e) { out(e); }
function onPlane(e) { out(e); }
function onModes(e) { out(e); }
function onWorkOffset(e) { out(e); }
function onBlending(e) { out(e); }
// toolChange {manual, number, message}: by hand (message, then a stop) or
// T.. M6; lengthOffset {h}.
function onToolChange(e) { out(e); }
function onLengthOffset(e) { out(e); }
// spindleSpeed {rpm}, spindle {on, dir: "cw"/"ccw"}, dwell {seconds},
// coolant {mode: "mist"/"flood"/"off"}, overrides {on}.
function onSpindleSpeed(e) { out(e); }
function onSpindle(e) { out(e); }
function onDwell(e) { out(e); }
function onCoolant(e) { out(e); }
function onOverrides(e) { out(e); }
// cutterComp {side: "left"/"right"/null}: radius compensation for the wear on
// or off; its value (parameter {name, value}) and the check of it (condition).
function onCutterComp(e) { out(e); }
function onParameter(e) { out(e); }
function onCondition(e) { out(e); }
// safeLift {z}: up to z if the tool is lower (z is above stock and fixtures).
function onSafeLift(e) { out(e); }
// rapid / linear {x, y, z, a, s, f} (null: not written),
// arc {cw, x, y, z, i, j, f} (i, j from the start point),
// feed {f}, drill {x, y, z, r, q} (G98: back to the start height),
// cycleOff, rigidTap {x, y, z, pitch}, feedMode {inverse}.
function onRapid(e) { out(e); }
function onLinear(e) { out(e); }
function onArc(e) { out(e); }
function onFeed(e) { out(e); }
function onDrill(e) { out(e); }
function onCycleOff(e) { out(e); }
function onRigidTap(e) { out(e); }
function onFeedMode(e) { out(e); }
// machineRetract {z} (G53), rotary {axis, angle}, clamp / unclamp {code}.
function onMachineRetract(e) { out(e); }
function onRotary(e) { out(e); }
function onClamp(e) { out(e); }
function onUnclamp(e) { out(e); }
// stop {optional}, end.
function onStop(e) { out(e); }
function onEnd(e) { out(e); }

// cam-develop post processor: QtPlasmaC (LinuxCNC plasma).
//
// Plates without Z (QtPlasmaC controls the height), small holes and slow
// places with reduced velocity (M67 E3) and the height control off (M62 P2),
// the material as QtPlasmaC's magic comment; tubes on the rotary axis in the
// tube mode (#<tube-cut>=1: the program probes with G38.2 and moves Z) or
// like a plate. The checked program already is QtPlasmaC: each event is
// written as it is. Lines with parameters, expressions or conditions are
// compared with the checked program as written.

var description = "QtPlasmaC";

var capabilities = {
  plasma: true,
  rotary: true,
  simultaneous: true,
  maxLineLength: 0,
};

function out(e) { writeln(e.raw); }

// Notes; the magic comment (o=0, nu=.., na=..) is a comment, too.
function onComment(e) { out(e); }
function onMessage(e) { out(e); }
// plasmaModes: G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97.
function onPlasmaModes(e) { out(e); }
// velocity {percent, sync}: M67 E3 (with the motion) / M68 E3.
function onVelocity(e) { out(e); }
// cutFeed: F#<_hal[plasmac.cut-feed-rate]>.
function onCutFeed(e) { out(e); }
// thc {off, sync}: M62 / M63 P2 (with the motion), M64 / M65 P2.
function onThc(e) { out(e); }
// torch {on}: M3 $0 S1 / M5 $0; allOff: M5 $-1.
function onTorch(e) { out(e); }
function onAllOff(e) { out(e); }
// parameter {name, value}, condition (o.. if / endif), probe {z, f}.
function onParameter(e) { out(e); }
function onCondition(e) { out(e); }
function onProbe(e) { out(e); }
// rapid / linear {x, y, z, zExpr, a, f}, feedMode {inverse}, rotary,
// dwell {seconds}, machineRetract {z, zExpr}, end.
function onRapid(e) { out(e); }
function onLinear(e) { out(e); }
function onFeedMode(e) { out(e); }
function onRotary(e) { out(e); }
function onDwell(e) { out(e); }
function onMachineRetract(e) { out(e); }
function onEnd(e) { out(e); }

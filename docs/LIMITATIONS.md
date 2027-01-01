# Limitations of CAMbene in detail

[Deutsch](GRENZEN.md) · **English**

The short version is in the [README](../README.md#what-the-program-cannot-do).
This page lists every limitation the code shows.

## Machine and axes

- **3+1 axes as a rule.** While cutting, only X, Y and Z move. The single
  rotary axis (A, B or C) only positions and is then clamped.
- **Simultaneous 4-axis only about the rotary axis**, with mantle clearing,
  profile turning, all-round 3D, wrapping, wrapped V-carving and wrapped
  engraving.
- **Mantle clearing:**
  - only cylinders about the rotary axis; cones and free shapes are left
  - about 4 mm distance is kept from the chuck jaws; what stands there and in
    the jaws is not removed
  - end mills only, no finishing pass
  - on a shaft without wrapped features the auto plan uses it only if one of
    its cylinders encloses the whole part, and not in a further clamping;
    otherwise use the tile
  - a tube counts as a solid bar
  - only without axis limits does the axis turn one way only, and only in the
    levels that run all round; the levels over the corners of a box run along
    the axis at fixed angles
- **Profile turning:**
  - only the outside about the rotary axis, the tool always radial; coves
    narrower than the cutter are finished only as far as the ball mill
    reaches into them
  - roughing with an end mill or bull nose up to Ø16, finishing only with a
    ball mill from the tool table; without one there is roughing only
  - ridges of about 0.02 mm are left, up to about 0.08 mm at sharp turns of
    the profile
  - flat and non-round faces (square ends) are only turned down to their
    circumscribed circle; the faces themselves need a 3+1 strategy
  - needs an endless rotary axis or at least 360° of travel, and the part
    clamped on the rotary axis
  - only without axis limits does the axis turn one way only (finishing as
    a helix); otherwise it changes direction with every ring. Climb or
    conventional milling is not chosen
  - the material is modelled rotationally symmetric: box-shaped stock counts
    at each place with its largest radius
  - long programs: a 300 mm baluster has about 150,000 lines, at 1200 mm/min
    about 2 h of roughing and over 1 h of finishing
  - the auto plan uses it only when more than a quarter of the length is
    curved turned faces; otherwise use the tile
- **All-round 3D:**
  - the tool always stands radial: undercuts, places hidden from outside
    along the radius (such as between the legs of a figure), are not
    reached; for each angle and place only the outermost point counts
  - roughing with an end mill or bull nose up to Ø16 (at most 40 % of the
    part's diameter), finishing with the largest ball mill up to 10 % of the
    part's diameter, otherwise the smallest; without a ball mill there is
    roughing only
  - the auto plan leaves it out when at most 0.1 mm of stock stands over the
    mantle and all recesses belong to recognised lettering that has its own
    operation. With a chamfer at the free end, a sunk relief or lettering
    without a suitable tool it is planned as usual
  - finishing does not know the material the roughing left: where the
    roughing stayed higher by the jaws than the finishing, the ball mill
    takes the rest in one go
  - by the chuck and jaws material is left where the holder would otherwise
    hit them; with a short clamped part and a short stickout the part's end
    on the jaw side stays unmachined
  - the stock counts rotationally symmetric: with box-shaped stock roughing
    starts at its corners and runs through air over its faces
  - needs an endless rotary axis or at least 360° of travel, and the part
    clamped on the rotary axis; climb or conventional milling is not chosen
  - the map of the part has at most 4 million cells (at least 0.1 mm): it
    gets coarser on large parts
  - long programs: finishing a Ø30 × 120 bar with a Ø6 ball has about
    90,000 points; the collision check on export then takes up to a minute
  - the auto plan uses it only for a mesh (STL relief), a STEP part via the
    tile
- **Wrapping:**
  - slots, pockets and ring grooves on the surface of a shaft, at most 10 mm
    deep, with a floor concentric with the axis
  - walls radial to the axis only (planes square to the axis or through it,
    for text curved faces made of rays from the axis); grooves with V-shaped
    flanks are milled by wrapped V-carving, other sloped walls are not
    recognised
  - end mills only; the tool axis always points through the rotary axis
  - some material is left at the side walls (along the axis): in the corner at
    the floor, on a Ø50 shaft, about 0.75 mm high with a Ø12 cutter, 0.2 mm
    with Ø6 and 0.05 mm with Ø3, and above it a thin wedge that widens
    outwards; use a small cutter for accurate side walls
  - the shaft must be clamped on the rotary axis and the axis centre known
  - if the shaft is not clamped, the auto plan leaves these features out and
    says so
- **Wrapped V-carving:**
  - only with a pointed tool (engraving point, chamfer mill, V-bit or taper
    mill with an angle up to 150°); the depth follows the width of the strokes
    and goes at most as far as the cone of the tool is wide
  - radial walls become V flanks; use wrapping for straight walls
  - the auto plan takes it only for grooves, lettering and pictures with V
    flanks: on a STEP part and on a clamped round bar from STL
  - on a STEP part both flanks must be equally steep (at most 10 mm deep); a
    tool more pointed than the groove goes only down to the groove's depth and
    then does not finish the flanks (with a note)
- **Wrapped engraving:**
  - runs along the middle of each stroke only once; wide places and the stock
    standing over the mantle are not cleared
  - the depth is the same everywhere; with a pointed tool it gets less where
    the stroke is narrower than the groove; end and ball mills must fit into
    the stroke, otherwise the program asks
  - the auto plan uses it only for drawings laid on that follow the lines,
    otherwise only the "Wrap E" tile does
- **Winding a drawing round the mantle:**
  - only for engraving and only on cylindrical mantles lying along X or Y that
    reach the highest point of the part; not on cones and not on meshes (STL)
  - the drawing must fit on the mantle as a whole and goes round it once at
    most
- For wrapped V-carving and wrapped engraving the shaft must be clamped on the
  rotary axis too.
- **No 5-axis machining** and no second rotary axis.
  Orientations that only a second rotary axis could reach are rejected.
- **No turning, no wire EDM, no bending.**
- Without a rotary axis set up, pockets, slots, bosses and chamfers are only
  recognized from the top (+Z). The part must then be turned over by hand
  ("Face on table").

## Import

- **No IGES, OBJ, Parasolid** and no native CAD format.
- An STL stores no unit: its numbers are read in the unit of the setup
  (Language → Unit). If that is not the file's, the part is 25.4 times too small
  or too large. Only a closed mesh with at most 400 faces after
  thinning out (deviation up to 0.02 mm) becomes a solid. Any other, and
  edgy reliefs and long figures without a hole or round wall, is loaded as a
  relief: only 3D roughing and 3D finishing from above or all-round 3D on
  the rotary axis, no holes or pockets.
- DXF only as an ASCII file and only as a 2D drawing that becomes a plate.
  Open chains are ignored; text, dimensions and hatches are not read.
- G-code import is a simplified subset only:
  - arcs only in XY; they are split into short lines
  - M6 is ignored
  - no cycles, no variables and subprograms
- The STEP file is not embedded in the project; it must stay at the saved
  location.
- **Arranging parts:**
  - only STEP files with closed solids, no reliefs from STL
  - added parts stand as in their files and are turned about Z only; only the
    one loaded first keeps a side you laid it on
  - all parts share one NC program. With "One block per part" in the stock
    window the same allowance applies to all blocks. Parts that lie in one
    another seen from above come from one block
  - own zero points per block: nine at most (G54 to G59.3), the RS274NGC
    standard allows no more; six (G54 to G59) except on LinuxCNC. They count
    over all blocks and setup directions, not with a position of the rotary axis. With several
    setups they apply in the first one only; after it there is one common zero
    point again
  - the checks take the blocks as they are drawn. If they stand closer together
    on the machine, the tool can hit the neighbour
  - an auto plan for one part only works when milling on the table, not on the
    rotary axis and not for plasma cutting
  - with "part by part" the program does not check whether a part already cut
    free is still held while the next one is machined
  - the distance counts between the outlines without their recesses: no second
    part fits into the corner of an L-shaped one
  - over a low part beside a high one the stock is cleared down to its height;
    with large differences that takes long
  - after arranging again or removing a part, stock and plan have to be made
    again
  - bodies from one common file can only be removed together
- **Reload model:** STEP files only. Features are matched by kind,
  direction, place and size. Of several bores of the same size that all moved,
  the nearest one counts; with equal operations that makes no difference. All
  toolpaths and the later clampings are dropped, and so are mantle clearing,
  profile turning, all-round 3D and features put together by hand from faces
  that have no counterpart.
- **Sent again:** a second start with a file goes to an open window only
  when that one has a STEP file loaded and the new one is a STEP file too.
  Whether it belongs to that part is your answer to the question. Whether the
  window comes to the front or only asks for attention in the task bar is up
  to the desktop.

## Recognition

- Holes only from cylindrical inner faces.
- Bosses only cylindrical.
- Slots only straight or D-shaped.
- Cut-outs only with vertical walls.
- Chamfers from the model only between 10° and 80° to the spindle axis.
- Engravings only as flat grooves with straight walls (up to 3 mm wide, 2 mm
  deep).
- Freeform surfaces (B-spline, sphere, torus) are only recognized as
  connected "free-form" features; there is only 3D roughing, 3D finishing
  3D rest finishing and pencil finishing for them.
- Faces no recognition takes (such as the outer cylinders of a turned part)
  are grouped as "Face …" features: selectable, but without a strategy; the
  automatic plan leaves them out.
- Features are recognized one body at a time. Bodies that touch (a floor
  plate in the opening of a frame) are not joined: each is planned on its
  own, and paths that run into the neighbouring body are refused with the
  advice to join the bodies in CAD.

## Toolpaths and tools

- **2.5D toolpaths** plus 3D roughing and 3D finishing.
- **Step milling:** a stair as high as the step height stays between the
  steps; the slanted face only becomes smooth with 3D finishing. Both go
  up to about 60° of slope. It is
  computed like the 3D roughing and needs its B-Rep of the part.
- **3D roughing in levels only:**
  - vertical tool axis and a stock only
  - "3D part" only for a model with one body; with "3D feature" the entry
    helix can reach a little beyond the feature's area
  - end mill or bull nose; a ball nose works but leaves more between the
    levels
  - pockets open from above are cleared too (entry from inside, helix);
    cavities under a roof (undercuts) are left standing
  - what earlier operations took is left out; short ways through the air stay
    where going up and down again would take longer or no entry is allowed
  - the steps between the levels are then cleared at intermediate levels
    (⅓ stepdown apart) with rings around the part; steps of up to ⅓ stepdown
    remain for the 3D finishing. Where the clearing finds no entry (free from
    above, beside the stock with the safety distance) or the levels left more
    than one stepdown, the full step stays (with a note). So does a narrow
    place without room to enter (such as the bottom of a hollow). If more is
    left than one finishing pass may take, the finishing runs parallel rows in
    layers; if that does not work either, the engagement guard rejects the
    finishing path
  - an undercut between two sections (every 0.5 mm) may be approached closer
    than the allowance; the part check verifies the path afterwards
  - auto plan adds it only for free-form features (with 3D finishing);
    otherwise through the tile
- **3D finishing is 3-axis only:**
  - ball and bull nose mills follow the surface; a flat end mill does too,
    but leaves steps between the passes on slopes
  - engraving points and taper mills with a known angle work too, in parallel
    rows; other tools are rejected
  - rest finishing: the auto plan adds it by the shape of the surface; ridges
    between the rows before (up to 0.3 mm) are no rest. On walls steeper than
    about 80° no rest is calculated
  - on reliefs and STEP surfaces a ball mill comes down to the model to a few
    hundredths of a millimetre; beside steep walls the path stays 0.03 to
    0.1 mm higher, and so it does with end mills, bull nose mills and
    engraving points
  - end mills and bull nose mills cut steep flanks going up and run back and
    forth there, which makes the path longer; on the flanks they leave
    steps. In rare cases the check still refuses such a path. A ball end mill
    is the better tool for it
  - levels coarse / good / fine: the heights of the ridges for each material
    are rules of thumb and hold on level ground; a level does not choose
    speed, feed or tool. Only with ball and bull nose end mills
  - direction of the rows: an angle other than 0° or the pass across them runs
    rows instead of Z levels on a STEP surface; the auto plan always runs the
    rows along X. The stepover counts as seen from above, on steep flanks of
    a relief it gets wider on the surface. "Even spacing on flanks too" puts
    more rows in between there: only on reliefs, with a ball end mill and
    without the pass across; the auto plan does not switch it on. Rows closer
    than a quarter of the stepover set are not added. Where the ball is too
    big for a groove it does not help
  - pencil finishing: only on features that 3D finishing takes too (free-form,
    relief, pocket, slanted face). The auto plan adds it only on free-form
    surfaces and reliefs, from 20 mm of inner edges on.
    Flanks that bend by less than about 20° are no inner edge, nor is one
    shorter than 1 mm. The outline of a relief is followed by the 3D
    finishing. About 0.1 mm is kept from vertical walls, more on large parts.
    Short, steep inner edges with too much material left for an entry are
    left out (with a note)
  - undercuts count as unreachable and are left out
  - after a 3D roughing, at most one intermediate step (⅓ stepdown) plus
    the allowance (and 0.6 mm) is assumed to be left on the part; the
    entries start above it. If the step clearing left pieces out, a whole
    stepdown counts
- **Drill point:**
  - drills and spot drills remove as a cone (tip angle from the tool table,
    else 118° / 90°); thread mills only as a flat disc.
  - Through holes are drilled deeper by the point length plus 0.5 mm, at
    most down to the stock underside. A hole ending at the underside goes
    deeper only with a sacrificial plate; without one a cone ring stays at
    the bottom, shown by the rest material check.
  - A blind hole with a flat bottom is milled flat after drilling, with an
    end mill without corner radius ("Flatten hole bottom": a helix from the
    depth down to which the bore has its full Ø). The mill must be at least
    0.1 mm smaller than the drill and able to run the helix; without one the
    cone of the drill point stays (with a note). Reaming, thread milling and
    tapping then go down to the floor; without the floor milling (or when its
    path was refused) only as deep as the drilled bore has its full diameter.
- **Tapping kept simple:**
  - internal, right-hand, straight threads only (no NPT), one pass without
    chip breaking
  - The machine profile says how the machine taps ("Machine and axes" →
    "Tapping"). With a spindle encoder the export writes `G33.1`. Without
    one it uses a floating tap holder: G1 in, M4, G1 out, M3, with the
    overrides off in between (M49/M48). If nothing is set, the export is
    refused.
  - The planner taps a thread only when the STEP file names it and a
    matching tap (nominal Ø, pitch, length) is in the table. Otherwise it
    drills only the core hole; the thread is added by hand. The "core hole
    …?" button in the feature tree adds tapping when a matching tap is
    there, else thread milling.
  - The lead is always taken as form C (3 threads). In a blind hole the full
    thread ends 3 pitches above the depth where the bore has its full Ø. In
    a through hole with no room below, the last threads stay incomplete;
    the path carries a note.
  - The spindle speed is an assumption (vc 8 m/min); above 30 m/min it is
    refused. Force and power are not checked.
  - The material model removes only the core hole; the thread ring stays
    material for later operations.
- **Reaming kept simple:**
  - one pass in and out at feed, no dwell
  - fits (H7 etc.) are not read from STEP. The planner reams only when there
    is no drill of the hole size but a reamer; otherwise add "Reiben" by hand.
  - The cutting values are an assumption from the drilling values (40 % of
    the cutting speed, 2.5 × the feed per revolution).
  - The reaming allowance (0.05–0.5 mm) is checked from the tool data. The
    material model is too coarse for it; it only detects a hole that is not
    pre-drilled or not deep enough.
- No pocket clearing with a tapered mill.
- Corner rework needs a pocket or contour on the same feature before it, and
  an end mill or bull nose. The auto plan adds it only with a smaller cutter
  at hand that reaches deep enough.
- Stock only as a box, rotated box, cylinder or coarse voxel model, not as an
  arbitrary body.
- If trochoidal clearing is not possible, the program falls back to stock
  clearing (with a note).

## NC export

- **Post processors as JavaScript** in the data folder (`posts`): shipped are
  LinuxCNC, Fanuc, Haas, Heidenhain, Grbl 1.1, grblHAL, FluidNC, Mach3, Mach4,
  UCCNC and QtPlasmaC; no script for Siemens or WinPC-NC. Tapping exists
  for LinuxCNC, UCCNC, Fanuc (there rigid with M29 only), Haas (rigid
  only, without M29) and Heidenhain (rigid only, cycle 207), simultaneous 4-axis for LinuxCNC, Haas and UCCNC, the rotary axis not for the Grbl family and Heidenhain, and M6
  not for Grbl and FluidNC. Read back, the output of a script must do the
  same as the checked program; lines with parameters, expressions or
  conditions (QtPlasmaC tube mode) must stay word for word the same for
  this. The reader knows no macros (`G65`), no `G28`/`G30`, no cutter radius
  compensation and no cycles except G81/G83 and G84 as Fanuc-style rigid
  tapping. Run a new program in the air first.
- **Heidenhain:** Klartext only, millimetres only, three axes only (no
  `PLANE`, no `M128`), only with M6 and the tool length from the tool table.
  The work offsets are fixed to rows 1 to 6 of the preset table. In deep
  drilling with cycle 200 the first peck ends as in the checked program, the
  later ones are up to 0.2 mm shorter. The retract with `M91` counts from the
  machine datum; whether that is at the top depends on the machine. The
  program carries the proposed file name, not one changed in the save dialog.
- **G0/G1**, plus `G33.1` for tapping with a spindle encoder; `G2`/`G3`
  and `G81`/`G83` when switched on in the machine profile.
- **Cutter compensation (G41/G42)** only to adjust the size, at most 0.2 mm
  per side, with LinuxCNC, Fanuc and Haas and in millimetres only: for outer
  contours with a
  lead-in arc and for helical boring. Not for inner contours, pockets, slots,
  holding tabs and adaptive contour milling. The path still contains the
  cutter radius. It is checked and simulated with a correction of 0; nothing
  checks what the value entered shifts. On a Fanuc or Haas the value stands in
  the machine's table, where nothing limits it either. This has not been tried
  on a Fanuc or Haas. Run the program in the air first.
- **Arcs only in XY** (G17), with the centre as `I J`, optionally helical.
  No `R`, no full circle (`P`), no arc over 350°. Internally the toolpaths
  stay polygons. An arc replaces a run of feed moves only when every point
  is within 0.002 mm and every chord within 0.005 mm of the arc. For this,
  circles are split more finely (0.004 mm chord error), the outlines from
  the STEP file too (except at chamfers); that makes toolpaths without arcs longer. Ellipses,
  splines and freeform toolpaths stay lines.
- **Drilling cycles G81 and G83 only**, always with G98 (back to the start
  height) and G80 after; no G73 (chip breaking), no cycles for reaming or
  helix boring. How far G83 rapids back into the hole after clearing the
  chips is set by `G83_PECK_CLEARANCE` in the machine's INI. The program does
  not know the value and only checks that this rapid stays in the part
  already drilled; the value must be positive and smaller than the peck. The
  control computes the intermediate depths from R and Q; they differ by at
  most 0.001 mm from the checked path. A hole that does not fit a cycle
  exactly stays as single moves.
- Absolute only (G90), no G91. Milling programs in millimetres (G21) or inches
  (G20), plasma programs in millimetres only.
- The control's look-ahead is not modelled.
- A 3+1 program can only be exported if rotary axis output is switched on in
  the setup.
- A rotary axis without entered limits counts as endless. Whether the
  machine can do that (cables, hoses at the chuck) is not checked.
- Rotary positions are only planned for a part clamped in the chuck of the
  rotary axis. A part lying on the table gets a finding for its underside
  (re-clamping needed).
- Unsafe toolpaths, or toolpaths that cannot be checked, are not exported.

## Plasma cutting

- Only flat plates with vertical walls and openings in the wall of round,
  square and rectangular tubes on the rotary axis. The contours come from a
  section at half the thickness of plate or wall. No bevels or angled cuts.
- Tubes are cut to length only at ends the stock reaches beyond. Square and
  rectangular tubes only with flat ends (straight or mitred) and only in the
  tube mode; without it the height control cannot follow the corners. The
  torch stands square to the surface, so a mitre is no bevelled face. The
  tube must sit centred on the rotary axis; other parts in the chuck are
  refused.
- Cutting is from above only; a tilted work offset is refused.
  For a tube the axis turns the opening up.
- Copies lay out one part in a grid. Nesting lays out different parts of one
  thickness automatically: well, but not guaranteed the tightest, and without
  moving them by hand. Cuts are shared only on straight edges from 10 mm on. A
  sheet holds for the kerf it was laid out with; outlines too close together for
  another material are refused. A STEP file with several
  bodies stays together as a whole.
- **Roles of the bodies** (finished part, stock, fixture, reference geometry):
  - the program guesses no role; with several bodies you decide
  - fixtures from the file move with the model, also when it is clamped anew
  - reference geometry is checked nowhere; only you know whether the body
    really is not there on the machine
  - an older program version does not open projects with roles
- The values for cutting slower depend on the plasma source; these rules are off
  by default.
- Common cut when making copies only for parts with straight edges on all four
  sides (corners may be rounded, chamfered or notched); otherwise the copies
  are laid out with a web. For such parts that are not rectangles, the further
  cuts begin in the kerf already cut (pierce in the kerf), and the leftover
  corners between four parts fall out.
- Holes smaller than the kerf are not cut.
- The program is for QtPlasmaC (LinuxCNC) only. QtPlasmaC controls height
  and THC; the program has no Z. The exception is tubes in tube mode (LinuxCNC
  2.10 and later): Z comes from the program, THC is off.
- Run tube programs without the arc first.
- With Plasma no machine table is shown or checked.

## Laser cutting

- The laser uses the planning of the plasma cutter; the limits above hold here
  too.
- The program does not switch power, gas, pressure, focus or pulse frequency.
  They are text in the program header.
- Piercing knows height and time only, no power steps.
- Texts and drawings laid on are engraved on flat faces from above and round
  round tubes and shafts in the chuck; no square tubes in the chuck and no
  photos. Engraving and cutting go into two programs. The depth is not
  calculated.
- QtPlasmaC treats every engraved line like a cut with a start of its own. Many
  short lines therefore take long.
- The smallest kerf is 0.1 mm.
- In tube mode the program probes the tube with `G38.2`. The laser head needs a
  switching signal for that.
- The shipped values are examples, not a maker's data.

## Collision and simulation

- Tools whose cutting geometry is not modelled get no release.
- If the numerical accuracy is not enough for a segment, it counts as unsafe
  and is blocked.
- The machine is only taken into account as table, spindle nose and work
  envelope, not as a complete machine model.
- In turned 3+1 setups the simulation checks along the setup's tool axis.
  Table and work envelope do not turn with it. If the axis centre is not
  known, the check against table and work envelope is skipped there (as in
  the export).
- With wrapping the simulation checks fixtures, table and work envelope at
  every position. Rapids in the material are checked when the path is
  calculated and at export, not during playback.
- **Check against the finished part:**
  - it finds narrow ribs and pins between the rays of its 0.5 mm grid too;
    lower than 0.1 mm they count as curvature of the surface
  - sideways cuts into a wall are reported from about 0.25 mm on only
  - reliefs from STL are checked in the 0.5 mm grid only
- **Measure surface:**
  - it measures along the vertical rays of the simulation (about 0.2 mm apart,
    coarser on large parts), on bars on the rotary axis square to the axis
  - surfaces steeper than 80° to them and covered ones are not measured
  - it is for comparing, the export does not depend on it
- For the stepdown check of later operations the material removed by wrapping
  counts as still present (the safe side).

## Platform

- **Developed and tested on Linux** (x86-64). For Windows there
  is a portable ZIP; the comparison tests on the reference part run there, but
  not all tests with every change. The scripts are Bash (Git Bash on Windows).
- **macOS is experimental:** a ZIP only for Macs with an Apple chip, macOS 13.3
  or newer. The build checks start, import and planning on a test part
  automatically; the other tests do not run there. The app is not registered with Apple and has to be allowed in
  System Settings at the first start. The program does not install updates by
  itself there.
- Under Wayland the window runs through XWayland. With
  `CAM_DEVELOP_WAYLAND=1` it runs natively on Wayland.
- The CAD kernel (Open CASCADE) is not thread-safe. That is why the import
  runs in a separate process and the tests run one by one.

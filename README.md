# CAMbene

[Deutsch](README.de.md) · **English**

Website with videos (in German): **[cambene.de](https://cambene.de)**

> [!WARNING]
> **Use at your own risk.** CAMbene is under development. Every NC
> program it produces must be checked before it runs on a real machine: in
> the simulation, with a dry run above the workpiece and with reduced feed.
> No liability is accepted for damage to machine, tool, workpiece or persons
> (sections 7 and 8 of the [license](LICENSE)).

Up to version 0.7.96 the program was called cam-develop. CAMbene takes
tools and settings over at its first start.

*The moment I love most is when an idea turns into something real. That's how
CAMbene came about: a CAM program for CNC machines that helps bring ideas
to life. Free for everyone, especially for those who find certain other
programs simply too expensive. Greetings to Autodesk ;)*

CAM program for milling machines, plasma and laser cutters, written in Rust. It
loads a STEP or STL model, recognizes the machining features, plans the
machining, generates toolpaths, checks and simulates them, and writes an NC
program for LinuxCNC, Fanuc, Haas, Heidenhain, Grbl, grblHAL, FluidNC, Mach3, Mach4 or
UCCNC. For the plasma or laser cutter it plans plates from STEP or DXF and round and
rectangular tubes on the rotary axis, and writes a program for QtPlasmaC.

The user interface is available in German and English (Setup → Language;
on first start the system language applies). The animations below show the
German interface.

![Workflow: load model, stock, Auto-Plan, toolpaths, simulation](docs/demo.gif)

*Load model → stock from the model → Auto-Plan → compute toolpaths
(time-lapse) → simulation with material removal. Record it again with
`bash scripts/record-demo.sh`.*

![Shaft on the 4th axis: clamping, stock, Auto-Plan, toolpaths, simulation](docs/demo_wrap.gif)

*4th axis: clamp the shaft in the chuck → round stock → Auto-Plan → clear the
mantle and mill the wrapped grooves and pocket, simulated with the axis turning.*

![Baluster on the 4th axis: clamping, stock, Auto-Plan, profile turning, facing the square ends](docs/demo_baluster.gif)

*Turned part on the 4th axis: clamp the baluster in the chuck → round stock →
Auto-Plan → profile turning (roughing and finishing, the axis turning one way
throughout) → facing the sides of the square ends.*

![Round bar with lettering on the 4th axis: clamping, stock, wrapped V-carving, simulation](docs/demo_berlin.gif)

*Lettering on a round bar from an STL file: clamp the bar in the chuck → the
lettering and pictures are read from the mesh → V-carving wrapped round the
mantle with a 90° chamfer mill, simulated with the axis turning.*

One principle runs through the whole program: if a check cannot say for
certain that a toolpath is fine, the toolpath is blocked. The program then
states the reason instead of silently choosing a fallback.

**Download:** [CAMbene-x86_64.AppImage](https://github.com/gerrylenz/cambene/releases/latest/download/CAMbene-x86_64.AppImage) – the newest version for
Linux x86_64 (glibc ≥ 2.39, e.g. Debian 13, Ubuntu 24.04, Fedora 40). Start:
`chmod +x CAMbene-x86_64.AppImage && ./CAMbene-x86_64.AppImage`.
Older versions and checksums are under
[Releases](https://github.com/gerrylenz/cambene/releases). Some
versions come with a portable ZIP for Windows, most recently
[v0.7.292](https://github.com/gerrylenz/cambene/releases/tag/v0.7.292): unpack it and
start `CAMbene.exe`. The program is developed and tested on Linux; the
comparison tests on the reference part also run on Windows.

**macOS (experimental):** [v0.7.292](https://github.com/gerrylenz/cambene/releases/tag/v0.7.292) has a ZIP for Macs with an
Apple chip, macOS 13.3 or newer: unpack it and start `CAMbene.app`. macOS
blocks the app at the first start because it is not registered with Apple;
allow it in System Settings → Privacy & Security. Start, import and planning
are checked automatically.

**Manual:** [`docs/MANUAL.md`](docs/MANUAL.md) explains every setting in the
setup in plain words and leads through examples from the first start to the
finished NC program.

### New in version 0.7 (since 0.6)

- **Start without a CAD file:** the **SHAPES** tab makes rectangle, frame,
  triangle, polygon, circle, shaft and tube from their sizes, with the stock
  to match.
- **Lay on drawings (DXF or SVG):** as an engraving, a pocket, an opening or
  the part cut out. In the 3D view you move, resize and stretch an engraving
  laid on with the mouse.
- **Write a text:** type it in the **SHAPES** tab, choose a font and lay it on
  like a drawing.
- **Wind round a tube or shaft:** the drawing is engraved with the 4th axis.
  Once all the way round, its start and end snap together.
- **Tube ends:** straight, mitred and shaped ends of round tubes are parted off
  on the rotary axis, with an end mill or the plasma cutter.
- **Windows and holes in round tubes:** milled from outside with the tube
  turned to them. Click an edge of a window and clear it or cut it out along
  its edge.
- **Your own tools and materials:** the tool table keeps yours apart from the
  standard ones. Plans use only your own tools, and the Auto-Plan only those
  you have ticked as available, those for the material of the stock first. Work
  materials with your own cutting values can be added.
- **Tool length sensor (LinuxCNC):** when tools are changed by hand, the
  program can measure each one on a fixed sensor.
- **Engraving:** exactly along the lines and as deep as the operation says.
  Where a drawing reaches beyond the part, the engraving ends at the part's
  edge.
- **Safe height:** sideways rapids run at least at the height from
  Setup → Safety.
- **Faster:** the check against the finished part runs on several cores.

Look at every new program in the simulation first, and run it in the air
first on the machine.

**Coming from 0.6 or older:** click **Toolpaths** once in existing projects,
saved toolpaths do not change by themselves. Before that, check the safe
height and, for engravings, the depth under **Heights**. All changes are
listed under [Releases](https://github.com/gerrylenz/cambene/releases).

### New in version 0.6 (since 0.5)

- **Several different parts on the table:** arrange them, move them with the
  mouse and mill them in one run, by tool or part by part.
- **Reload a changed model:** the operations go over to the new part. From
  0.6.50 on the CAD sends a part straight to CAMbene, for example
  SolidCraft with "Send to App"; the open window then asks whether to reload.
- **3D milling of reliefs and free forms:** rest finishing, pencil finishing,
  rows in a direction you choose, three levels for the surface, and a
  measurement of how much material still stands after finishing. Roughing
  leaves out what earlier operations have already taken.
- **Lettering on the rotary axis:** engraving along the centre line, and V
  grooves in the mantle are recognized on STEP parts too.
- **Adjusting the size at the machine:** cutter compensation (G41/G42) for
  outer contours and helical boring with LinuxCNC, Fanuc and Haas.
- **Heidenhain:** post processor for Klartext.
- **Engraving points** have a section of their own in the tool table.
- **Faster:** Auto-Plan and toolpaths of large parts are calculated on several
  cores (from 0.6.50 on).

⭐ **Like CAMbene?** A star at the top right of this page helps others
find the project and tells me the work on it is worth continuing.

---

## What the program can do

### Import

- **STEP** (`.step`, `.stp`). Assemblies are split into their bodies. The
  import runs in a separate process; if the CAD kernel crashes, the user
  interface stays open.
- **Thread callouts from STEP:** AP242 PMI such as `4X M12x1.75-6H`, and
  cosmetic threads without text. For the latter the program assumes a coarse
  thread and says so. `LH` in the text makes it a left-hand thread.
- **DXF** (ASCII, R12 to current): a 2D drawing becomes a plate.
  - Read: lines, arcs, circles, polylines with bulges, ellipses and splines,
    also inside blocks.
  - The elements are chained into closed contours; gaps up to 0.01 mm are
    closed.
  - Outer contours become material, inner ones openings. A window shows the
    size, pieces and openings and asks for the thickness, under the plasma for
    the line of the cut chart, which planning then uses too.
  - The plate is saved as STEP next to the DXF and then loaded like any STEP
    model.
- **STL** (binary or ASCII, in millimetres or inches):
  - A closed mesh becomes a solid with real planes and cylinders, so holes
    and pockets are recognized. It is saved as STEP next to the STL.
  - An open mesh, or one with too many faces (more than 400 after thinning
    out), is loaded as a **relief** and milled in 3D from above, or all
    round when clamped on the rotary axis (all-round 3D).
  - A closed mesh of few faces becomes a relief too when it has no hole or
    other round wall and its top consists of many sharp facets, or when it is
    a long figure.
  - The program decides this itself, without asking. An STL stores no unit;
    its numbers are read in the unit set under Setup → Language → Unit.
- **Toolpaths and G-code** (`.nc`, `.ngc`, `.gcode`, `.cnc`, `.txt`, …) to
  view and check toolpaths from elsewhere. Supported: G0/G1, G2/G3 in the XY
  plane, F, S, T, M3–M5, M7–M9, M0/M1 and plain XYZ tables. Programs in
  inches (`G20`) are converted to millimetres.
- **Tool library from Fusion 360** (`tools.json`, with holders). The libraries live in the `tools` folder of the data folder `~/.config/cambene`, chuck and vise jaws in `fixtures`; when they are missing or newer versions exist, the program offers to download them from GitHub at start (see [Data](#data)).
- **Projects** (`.camproj`).

### Feature recognition

The program recognizes features from the exact B-rep of the model:

- **Planar faces**
- **Pockets:** closed, open and through (cut-outs)
- **Holes:** through and blind holes, counterbores, countersinks, hole
  chamfers, drill point of blind holes
- **Threads** from STEP: ISO metric, UNC, UNF, NPT. If the hole is modelled at
  nominal size, the core hole is drilled.
- **Slots:** straight and D-shaped
- **Bosses:** cylindrical, including flange hubs
- **Contours:** outside and inside
- **Chamfers:** from the model or by picking edges in the viewport
- **Engravings:** flat grooves up to 3 mm wide and 2 mm deep, grouped into
  characters and words
- **Free-form surfaces**, including a curved surface made of many small STL
  facets, and **reliefs**
- **On the surface of a shaft:** slots, pockets, ring grooves and text wrapped
  round it (walls radial to the axis) up to 10 mm deep whose floor is
  concentric with the axis; also grooves and text with V-shaped flanks

With a rotary axis set up, it also recognizes features on the sides of the
part, from every direction the axis can reach (3+1). Recognized features can
be edited, excluded or added by hand in the browser.

### Preparation

- **Stock:** box or round, from the model with allowance, with fixed
  dimensions or from a selection. With a wall thickness a round stock is a
  tube, hollow in the simulation as well.
- **Work offsets** G54–G59, on LinuxCNC also G59.1–G59.3: from a selection, a stock corner or the stock
  center.
  A zero on the stock follows when the stock is made again; in the chuck of
  the 4th axis it lies on the axis at the stock's free end face.
- **Machine:**
  - T-slot table, vise jaws and spoilboard (toolpaths may only cut into it by
    a fixed depth)
  - size and STEP file of the table in the setup under "Machine"; an own file
    is copied into the `fixtures` folder, the table always comes from there
  - work envelope with soft limits
  - jaw chuck on the rotary axis, supplied as K11-65, -100, -160, -200 and
    -250 with three or four jaws (measure your own chuck); it can be aligned with a move tool
- **Placement on import:** the part goes to the middle of the table with its
  underside on the table top. The table stands with its front
  left corner and its underside in the machine zero (X0 Y0 Z0). This can be switched off in Setup; the
  part then stays at the coordinates of the file.
- **Roles of the bodies:** if the file holds several bodies, you say what they
  are with a right-click in the part tree: finished part, stock, fixture or
  reference geometry. A body without a role is protected like the finished
  part; as long as one is open, there is no NC program.
- **Simple parts without a CAD file** (tab **Shapes**): rectangle, frame,
  triangle, polygon and circle as a plate, plus shaft and tube. Enter the
  sizes and get an ordinary part, also beside a loaded one. A new part brings
  its stock without allowance, rectangular or round. Its STEP file is
  kept in the folder `shapes` in the app's data folder.
- **Add file** (**Project → Add file…**): another part from a STEP file goes
  beside the loaded one on the table, to a free place at a distance. The same
  file again makes a second piece.
- **Arrange parts** (Prepare → **Arrange**): different parts from STEP files,
  each with its number, lie side by side on the table and are milled in one
  run.
  - The window starts with what lies on the table already.
  - In the top view you move and turn every part with the mouse, or enter
    place and angle as numbers. "Arrange automatically" puts all close
    together.
  - Parts closer together than the minimum distance, or beside the area, turn
    red; the arrangement cannot be loaded then.
  - The arrangement is loaded as one model. Auto plan, simulation, collision
    check and NC program cover all parts together. Thread callouts and names
    from the files are kept.
  - A single part can be planned anew while the others keep their plan (right
    click on the part in the browser).
  - The order goes by tool over all parts (few tool changes) or part by part.
  - The parts come from one common plate or from single raw blocks with air
    between them. Every block gets its own vise jaws and, if you want, its own
    zero point (G54, G55 …).
- **Orient the part:** "Face on table" puts a face down;
  the part can also be turned ±90° about Z or clamped in the chuck of the A
  axis. If the program recognizes a shaft on import and a chuck stands on the
  table, it asks whether to clamp it on the rotary axis. It does not ask for
  flat, long parts. The chuck holds the
  stock: the jaws open to its size and the clamping length counts from its end
  (without stock, both apply to the part). Clicking a face chooses the
  clamping axis while the chuck is in view.
- **Tools:**
  - table with up to 199 tools
  - types: face mill, flat end mill, bull nose, ball end mill, chamfer mill,
    tapered mill, drill, spot drill, reamer, thread mill, tap
  - cutting materials carbide, HSS and ceramic
  - holder catalogue with 29 spindle interfaces (ER, ISO, SK, BT, CAT, HSK,
    TTS) and clamping types (collet, Weldon, shrink fit)
- **Setups:** each with its own work offset and, optionally, a rotary axis
  position.
- **Re-clamping:** once a clamping is planned, "Clamp+" (new clamping) keeps the part
  as it lies so you can lay any side down (the stock turns with it); "Turn
  over" turns it by 180° about X. The milled part becomes the stock of the
  new clamping: the model plus the allowance not milled away, with what was
  milled through left open. Auto-Plan leaves out features already finished
  and those the spindle cannot reach as the part lies. Where a clamping
  before left stock, in pocket corners say, it plans a rest operation with
  a smaller tool that cuts only there. Each clamping has its own pose, plan and NC program; you switch
  between them above the operation list, and the viewport shows only the one
  chosen.
- **Machine profile:** hobby or industrial, spindle power and torque, tool
  change manual (M0) or by M6.

### Planning

- **Auto-Plan:**
  - assigns a machining operation to each feature and picks suitable tools
  - on the rotary axis, prefers a tool whose holder clears the chuck
  - creates setups where needed
  - runs in the background with a progress display
  - if no tool fits, a finding with alternatives appears instead of a
    makeshift solution
- **Strategy not planned:** when a strategy you chose cannot plan anything, a
  window shows the reason large, below it what to do about it (such as which
  tool is missing) and the features concerned.
- **Order:** roughing before finishing, facing before pockets, drilling on
  the finished face, chamfers last. The outer contour comes after drilling
  (default), at the very end (only chamfers after it) or freely by its kind
  (Setup → Machine and axes → Outer contour). The rules hold when you
  reorder by hand too.
- **Strategies** (applied to selected features): facing, stock clearing,
  adaptive clearing (trochoidal), pocketing, contouring, slotting, centre
  drilling, drilling, reaming, thread milling, tapping, chamfering, engraving, V-carving, 3D roughing,
  3D finishing, mantle clearing, profile turning, all-round 3D, tube end
  milling and wrapping (simultaneous 4-axis).
- **Slotting:** takes the next smaller cutter and widens the slot on every
  layer from the middle out to both walls (true width, no full-width cut);
  a cutter as wide as the slot only when there is no smaller one.
  Optional finishing passes on the walls (count and ae per pass) on every layer.
- **Options per operation:**
  - roughing and finishing, allowance, finishing passes on floor and wall
  - plunge straight, by ramp or by helix; lead-in and lead-out on an arc or
    from outside
  - tabs, dogbones
  - cutter compensation (G41/G42) to adjust the size at the machine, for outer
    contours and helical boring; LinuxCNC, Fanuc and Haas
  - facing patterns: zigzag, spiral or trochoidal
- **Cutting data:**
  - from formulas (vc, fz, ae, ap, material removal rate, chip thickness)
  - cutting force after Kienzle; power and torque are checked against the
    spindle
  - about 40 materials in the ISO groups P, M, K, N, S, H and O, from wood
    and plastics through aluminium and steel to titanium and Inconel
- **Changing the tool of an operation:** another tool brings its own cutting
  data; for wall finishing the number of wall passes adapts too.

### Toolpaths

- **Facing:** zigzag, spiral or adaptive roughing, entry from outside or by
  ramp.
- **Side facing:** a face parallel to the tool axis (the end face of a shaft
  on the rotary axis, a side wall) with the cutter's periphery, level by
  level, descending beside the stock.
- **Clearing and pockets:**
  - adaptive clearing with its own core, around islands
  - spiral or zigzag pockets, chosen by comparing cost
  - wall finishing passes
- **Contour:** arc lead-in, ramp, tabs, optional adaptive profiling. Also
  inside windows, cut-outs and pocket rims.
- **Drilling:**
  - peck drilling with chip clearing (retract above the hole); optionally as
    drilling cycle G81/G83 in the program
  - helical boring with an end mill when no suitable drill is available
  - blind holes with a flat bottom: the drill point milled flat with an end
    mill after drilling
- **Centre drilling:** with the centre drill to the pilot length plus 0.5 mm of
  the cone, without a pilot until the cone is as wide as the hole, or to the
  depth set, as G81. As an
  operation of its own on marked holes, or with "Centre drill before
  drilling" (Setup → Machine) for every hole drilled with a drill, all of
  them in a row before the drilling. Holes milled out get none.
- **Reaming:** with a reamer into the pre-drilled hole, in and out at feed.
  If there is no drill of the hole size but a reamer, the planner pre-drills
  with a reaming allowance and reams afterwards.
- **Thread milling:** internal and external, helical with tangential lead-in
  and lead-out, several radial steps and a spring pass.
- **Tapping:** with a tap into the drilled core hole, feed = spindle speed ×
  pitch. With a spindle encoder as `G33.1`, otherwise in a tension-compression
  holder (G1, M4, G1); this is set in the machine profile. If the STEP file
  names the thread and a matching tap is available, the planner drills the
  core hole and then taps it. For a left-hand thread it drills only the core
  hole and points to thread milling.
- **Chamfering:** closed and open edge chains, outside and on openings.
- **Engraving:**
  - along the centre line of the lettering, with a zigzag ramp per level
  - with an end mill, tapered mill or engraving bit
  - if no tool fits exactly, the next best pointed tool is used, with a note
    that the engraving will only be approximate
- **V-carving:**
  - with a V-bit or engraving bit (tip angle up to 150°) along the centre
    line, as deep as the stroke width calls for
  - wide areas are cleared flat in levels down to the feature depth
- **Tool does not fit:** with a tool chosen by hand that does not suit an
  engraving, V-carving, pocket or slot, the program asks before calculating
  whether to create the path anyway, and states the width it cuts. The check
  against the finished part then allows only that cut.
- **Lay on a drawing** (SHAPES → **Lay on**, or **Template** straight
  for engraving): outlines from a DXF or SVG file go onto the loaded part. In
  the top view you drag them with the mouse, or enter position, width, angle
  and mirroring. They become:
  - **Engrave:** an engraving on the top face, either along the lines drawn
    or as areas for lettering (V-carving, middle of the strokes). Change
    its depth later in the operation under **Heights → Depth**. On a tube or
    a shaft the drawing is wound round the mantle and engraved on the 4th
    axis (tick “Wind round the mantle”). A click in the 3D view marks the
    engraving: then you move it with the mouse and change its size at the
    frame. Laid on flat, only what lies on the part is engraved
  - **Mill a pocket:** pockets of their own depth in the part
  - **Opening:** openings right through the part, by plasma too
  - **Cut out:** the drawing becomes the part and the loaded part its plate,
    for milling or for the plasma cutter
  - except when engraving, a new STEP file is written beside the model
    (`…_zeichnung1.step`); the old one stays as it is
  - the automatic plan V-carves areas when a pointed tool is available,
    otherwise engraves it
  - SVG: filled shapes only; convert text to paths first
- **Lay on a text** (SHAPES → **Text**): type one or more lines and choose
  any TrueType or OpenType font of the computer; one is built in. Only fonts
  that have all characters of the text are offered, each name written in its
  own font. Letter
  height, letter and line spacing and alignment can be set. The text is then
  laid on like a drawing: engraved, V-carved, milled as a pocket, cut through,
  cut out or wound round a shaft. Letters that overlap become one outline.
  Characters the font does not have are named in the window
  - **Single-line fonts:** 17 font families for engraving are built in, all
    with umlauts. Their letters are lines, not outlines: the tool runs once
    along each stroke
  - **Own fonts:** the font list opens a folder of the program; TTF, OTF and
    single-line SVG fonts copied there appear at once, without installing them
- **3D roughing:** clears in levels, adaptively like the clearing, with two
  tiles: "3D feature" only over the marked features (one tool radius larger
  all round), "3D part" without a selection the whole stock around the part
  down to its lowest point. Area and greatest depth can be changed in the
  operation window. On each level the part's
  silhouette above it plus the allowance (0.5 mm) stays as an island;
  pockets in it that are open from above are cleared too, with a helix
  from inside.
- **Step milling:** a slanted planar face on a machine that cannot tilt, in
  horizontal steps with a vertical spindle. The step height is the stepdown
  (default 1 mm), the steps reach the face (allowance selectable, default
  0); a stair stays between them. Own tile "Steps"; facing, stock clearing
  and adaptive on such a face, also in the auto plan, become step milling
  by themselves.
- **3D finishing:** Z levels in steep areas and parallel passes in flat ones;
  stepover can also come from the surface roughness. With a ball nose, bull
  nose or flat end mill. After a 3D roughing it enters above the material
  the roughing left. Where the roughing left more in a narrow hollow than one
  pass may take, it runs parallel rows in layers instead.
- **3D rest finishing:** a smaller ball end mill goes only where the large one
  left material, for example in inner corners and narrow hollows. The auto
  plan and the 3D finishing tile add it on free-form surfaces and reliefs
  when it is worth it. Engraving points and taper mills can be chosen by hand.
- **Corner rework:** after a pocket or contour with a large cutter, a smaller
  end mill goes only into the inner corners the large one could not reach,
  through the "Corners" tile or right in the auto plan.
- **Pencil finishing:** after the finishing, runs once along the inner edges
  where the cutter touches on two sides at once, for example at the foot of a
  wall or along the bottom of a narrow groove. On free-form surfaces and
  reliefs, through the "Pencil" tile; the auto plan adds it when it is worth
  it. Where material is still left it goes down in layers.
- **Reliefs:** roughed in levels, then finished in parallel rows with a ball
  end mill, back and forth without needless lifts; at the end it follows the
  outline. The direction of the rows can be chosen, with a second pass across
  them if wanted, or with more rows in between on steep flanks. The auto plan picks the ball by how fine the relief is and, where
  needed, adds a rest finishing with a smaller one.
- **Mantle clearing (simultaneous 4-axis):** mills off the excess stock around
  a shaft on the rotary axis, level by level down to the finished diameter, on
  a stepped shaft step by step. With box-shaped stock the corners go first; the
  last level runs all round. Without axis limits every level that runs all
  round is one helix, and the axis turns one way only. The stretch at the
  chuck jaws is left standing. Where stock stands over the shaft, the
  auto plan always puts it first; all other operations then start at the
  finished surface.
- **Profile turning (simultaneous 4-axis):** for turned parts such as
  balusters, spindles and knobs. The part turns, the cutter stands radial and
  follows the profile ring by ring: roughing in levels with an end mill
  (0.5 mm allowance) first, then finishing with a ball mill that takes only
  the material the roughing path really left. If the rotary axis has no
  limits it turns one way only, as on a lathe, and the finishing is one helix
  along the profile; with limits each ring goes there and back. The profile
  comes from the CAD model; flat faces (such as the square ends of a
  baluster) are left to the other strategies. The auto plan uses it when a part on the rotary axis has
  mostly curved turned faces; otherwise use the "Profile" tile.
- **All-round 3D (simultaneous 4-axis):** for free-form parts on the rotary
  axis, such as a figure from an STL or a bar with a V-carving. The program
  maps the mesh (or the triangles of a STEP model) about the rotary axis; the
  cutter stands radial and follows the shape all round. Roughing in radial
  levels with an end mill or bull nose (0.5 mm allowance) first, then
  finishing with a ball mill, the rings close enough to leave ridges of about
  0.02 mm. Without axis limits every level is one helix with a full ring at
  either end; with limits (at least 360°) each ring goes there and back. By
  the chuck and jaws the path lifts the cutter far enough for its holder to
  clear them and says how much is left there. After the import the program
  offers to clamp a long mesh, about as thick as it is wide, on the rotary axis; the auto plan then mills a
  clamped mesh all round instead of from above, otherwise use the "All round"
  tile.
- **Tube end milling (simultaneous 4-axis):** parts off the free end of a
  round tube on the 4th axis, straight, mitred or shaped. The tube turns, the
  end mill follows the edge in several depths until the scrap is off. The
  cutter always points at the middle of the tube: where the end slants through
  the wall a little stays, and the program says how much. The tube is nowhere
  shorter than drawn. The stock must stand out beyond the end. The auto-plan
  takes it for shaped ends, a straight end goes by the tile “Tube end”.
- **Wrapping (simultaneous 4-axis):** slots, pockets and ring grooves on the
  surface of a shaft. The rotary axis turns while cutting, the end mill always
  stands perpendicular to the surface. Level by level with a zigzag ramp,
  within the limits of the rotary axis; with box-shaped stock only where
  material is left. The auto plan uses wrapping once the shaft is clamped on
  the rotary axis.
- **Wrapped engraving (simultaneous 4-axis):** runs once along the centre line
  of lettering in the surface of a shaft, at a depth you set; wide places are
  not cleared. With a V-bit, engraving bit, end mill or ball mill. Chosen by
  hand; the auto plan keeps to wrapping and wrapped V-carving.
- **Calculate toolpaths** runs in the background with a
  progress display.

### Checks

- **Feasibility** per operation: the tool fits, its length is enough,
  material, power.
- **Fixed rules on every toolpath:**
  - never cut deeper than the step-down, never plunge into material
  - never go deeper below standing material than the tool reaches
  - part gouging on a ray grid of about 0.5 mm
- **Collision:** cutting edge, neck, shank, holder and spindle nose against
  table, fixtures, stock, part, rest material and work envelope.
  - hits can be visited one after another
  - report as `.txt` or `.csv`
  - Note: fixtures and the chuck are checked as the bodies shown (triangle
    mesh, sampled at 0.5 mm), with the chuck jaws opened to the part's
    clamping diameter. A safety margin from mesh deviation and sampling gap
    applies, about 0.5 mm for the chuck and about 0.3 mm for box jaws: a tool
    that comes closer already counts as a collision. Accessibility and safe
    heights still use the bounding boxes (safe side).
- **Rest material:** tracked for every move (height field, 3D voxels,
  Z-dexels).
- **Engagement angle** as a warning.
- **Rejected pocket toolpath:** when the engagement check rejects a pocket's
  toolpath (plunge, helix, stepdown), it is computed again with the next
  smaller cutter that fits and its cutting values, up to three times. The
  operation names the change and the reason.
- **Bodies that touch:** every body is planned by itself. If a path therefore
  runs into the body beside it, say with a floor plate set into a frame, it is
  rejected. The message names both bodies and advises joining them into one
  body in CAD.
- **Export lock:** a file is written only with unrestricted release. The
  written file is read back and compared with the toolpaths.
- **Confirmations:** the user confirms tool installation and clamping; the
  date is written into the NC program.

### Simulation

- Playback with material removal, step by step forwards and backwards.
- Jump to program stop, tool change, or the previous or next operation.
- Tool and holder to scale.
- Colour display of feed, progress and collision zones.
- Rest material coarse or fine. How fine it is shown while playing is set with
  the gear in the playback bar (coarse, medium, fine); paused it is always
  fine.
- **Measure surface:** shows after 3D finishing in figures how much material
  still stands above the model (shares up to 0.05, 0.1, 0.2 and 0.5 mm, the
  largest rest and where it is, surface cut too deep), beside the measurement
  before.
- **Bars on the rotary axis:** while only 4-axis simultaneous paths have cut,
  the simulation shows the rest material equally fine all round (0.1 mm,
  coarse 0.2 mm; coarser on large parts). The target/actual colours are then
  also calculated square to the axis.
- **3+1 view:** the part sits in the position of the rotary axis, the spindle
  stays vertical. With wrapping the part turns during playback.
- **Rotary axis by hand:**
  - click on the chuck turns +90°, Shift+click −90°
  - dragging turns in 5° steps, double-click returns to 0°
  - the view turns automatically with the selected operation, setup or
    feature

### NC export (LinuxCNC and other controls)

- A single toolpath in world or work coordinates, the whole program, or one
  setup.
- **File extension for LinuxCNC and Probe Basic:** the file must end in
  `.ngc` (proposed that way). Probe Basic does not open `.nc`; other
  extensions work only if they are listed as `PROGRAM_EXTENSION` under
  `[FILTER]` in the machine's INI file. For the other controls `.nc` is
  proposed.
- **Program structure:**
  - first line: name of the loaded file (DXF/STL, not the STEP file made of
    it) and the export date
  - G21, G90, G17, G64
  - dwell after spindle start, safe first approach
  - between operations spindle and coolant off, retract with G53
- **Tool change:** manual with M0 and a message, or `T… M6` with `G43 H…`.
  `G43` can be switched off when the control's M6 (remap) sets the tool
  length itself. Instead of `M6` an own M-code can be written (Setup → M6
  tool change → Command, e.g. `T5 M106`); the program is checked with M6,
  and the own code counts as a tool change when read back. A section right
  after one with the same tool gets no new change (no `T… M6`, no stop),
  only a comment.
- **3+1:** `G0 A…` with unclamping and clamping. The axis turns only with the
  spindle stopped and the tool retracted. An axis without entered limits
  counts as endless and turns to the next position the shortest way.
- **Simultaneous 4-axis:** `G1 X… Y… Z… A…` with the axis unclamped and the
  feed in inverse time (`G93`), only as an NC program, not as a single
  toolpath.
- **Arcs** (switched on in the machine profile): circles, helices and round
  outlines go into the program as `G2`/`G3` with `I J`, at most 0.007 mm off
  the checked path. The program gets much shorter.
- **Programs in inches** (Setup → Machine and axes → Unit of the NC program):
  milling programs are written in `G20`, positions with 5 decimals, feeds in
  inches/min. Planning and checking stay in millimetres; the inch program is read back and compared with the checked
  one.
- **Post processors as JavaScript** (Setup → Machine and axes → Control,
  for plasma Setup → Plasma → Control): each control is a file in the
  `posts` folder of the data folder. Shipped are `linuxcnc.js`, `fanuc.js`, `haas.js`, `heidenhain.js`,
  `grbl.js` (Grbl 1.1), `grblhal.js`, `fluidnc.js`, `mach3.js`, `mach4.js`,
  `uccnc.js` (UCCNC, e.g. Stepcraft) and `qtplasmac.js`; own files show up in the choice without rebuilding the
  program.
  - `fanuc.js` writes `%`, a program number `O1000`, every coordinate and
    feed with a decimal point (checked, since without one Fanuc may read
    thousandths), comments in capitals, rigid tapping as `M29 S…` with
    `G98 G84 … R… F…`, dwells as `G4 X…` and no blending word. Rotary axis
    yes; simultaneous 4-axis and the floating tap holder are refused.
    With parameter 1401 bit 1 at 0 a Fanuc does not run `G0` straight:
    slanted rapids below the safe height are therefore written as `G1 F5000`
    (setting: `G0` where the bit is 1). Its other settings (Setup → Machine,
    below the control) are off as shipped: sequence numbers, 3 or 4
    decimals, tool list, `M1`, preselected tool, optional `/` blocks, `G53`
    or `G28`, end position, contour control `G05.1 Q1` or `G08 P1`, arcs
    with `R`, tapping with `G95`.
  - `haas.js` (Haas mills, classic control and newer) writes a five-digit
    program number, dwell in milliseconds, rigid tapping as `G84` without
    `M29` and 4-axis simultaneous in inverse time. A Haas may not run `G0`
    straight: slanted rapids are written as `G1 F5000`. Its settings (Setup →
    Machine, below the control): program and sequence numbers, tool list,
    `M1`, preselected tool, optional `/` blocks, `G53` or `G28`, end position,
    `G187`, chip conveyor, coolant (`M8`, `M88`, `M83`, `M73`), arcs with `R`,
    tapping with `G95`. Not there: probing, tool measuring, 5 axes. Run a
    new program in the air first.
  - `heidenhain.js` (iTNC 530, TNC 320/620/640, TNC 7) writes Klartext (`.h`)
    instead of G-code: `TOOL CALL`, `L … FMAX`, circles as `CC`/`C`, helices as
    `CP IPA`, drilling as cycle 200, tapping as cycle 207, the retract with
    `M91`. G54 to G59 are rows 1 to 6 of the preset table (cycle 247). It
    needs tool change M6 with `G43 H…`, since `TOOL CALL` always takes the
    length from the tool table. Millimetres and three axes only; the rotary
    axis, simultaneous 4-axis and the floating tap holder are refused.
    Settings: notes, tool list, `M1`, `TOOL DEF`, path tolerance with
    cycle 32. Run a new program in the air first.
  - A script may declare settings of its own (`properties`, read with
    `property(id)`); they are shown there and kept in the machine profile.
  - `uccnc.js` writes `G4 P` in milliseconds (UCCNC's default), a plain
    `G64`, no o-words, `(MSG, …)` or `G91.1`, and one modal word per line
    with `T` apart from `M6`. Rigid (`G33.1`, spindle encoder) and floating
    tapping, rotary axis and simultaneous 4-axis stay as they are.
  - The program first builds and checks the NC program in its own form
    (LinuxCNC words). The script gets it as a sequence of events
    (`onRapid`, `onToolChange`, `onDrill`, …) and writes the program of its
    control from them. `linuxcnc.js` lists every event.
  - The output is read back and must do exactly what the checked program
    does: every move, cycle, dwell and stop, in the same work offset, with
    the same tool, spindle, coolant and feed. Otherwise the export is
    refused. A script may round to 3 decimals (0.0005 mm) and write whole
    feeds.
  - Each script states what its control can do (`capabilities`). What it
    cannot do is switched off beforehand (drilling cycles, arcs) or refused
    with the reason (M6, G43, tapping, rotary axis, simultaneous 4-axis).
  - The scripts run in a built-in JavaScript engine without access to files
    or network, with a time limit.
  - Grbl 1.1 and FluidNC: tool change by hand (M0), holes as G0/G1, at most
    79 characters a line. grblHAL: `T… M6` without `G43`, drilling cycles
    G81/G83. Mach3 and Mach4: `T… M6` with `G43 H…`, drilling cycles,
    positioned rotary axis, `G64` without tolerance. Tapping works
    with LinuxCNC, Fanuc, Haas, Heidenhain and UCCNC, simultaneous 4-axis with LinuxCNC,
    Haas and UCCNC.
  - If the chosen script is missing in the data folder, there is no export
    until the app data are loaded (see [Data](#data)).

### Plasma cutting

- **Choosing the process:** the card left of the ribbon shows the active
  process. A click drops **Milling**, **Plasma** and **Laser** below it. With
  Plasma the ribbon shows only the commands for the plasma cutter.
- **Cut chart** (Setup → Plasma): per material the thickness, kerf, feed,
  pierce height, pierce delay, cut height and current. Planning uses the
  marked row. If its thickness does not fit the part, the program warns when
  nesting and when planning, and likewise if the sheet was nested for another
  kerf. It makes no paths and no program until that is
  put right. After a change to the row the paths are outdated: compute them
  again (**Toolpaths**).
- **Plate planning:** the program sections the plate at half its height and
  so finds outlines and holes.
  - The path is offset by half the kerf, so the part keeps its size.
  - Lead-in arc from a pierce in the scrap, lead-out arc on outlines and
    angular holes.
  - Holes are cut before the outline.
  - Small round holes are cut slower and without height control, with an
    overcut at the end of the circle.
  - Holes smaller than the kerf are not cut; the program says so.
- **Copies:** a number of identical parts is laid out as squarely as
  possible on one sheet. The sheet is sized to the block, and the copies are
  shown in the view where they are cut.
  - **With a web:** an adjustable web stays between the parts; each part is
    cut on its own.
  - **Common cut** (parts with straight edges on all four sides, corners
    also rounded or chamfered): neighbours lie a kerf apart and share their
    straight edges; this saves cut length and pierces. Rectangles: first the
    holes, then the dividing lines, last the frame. Other parts are cut part
    by part after the holes, every common edge once; the further pieces
    begin in the kerf already cut, the scrap corners between the parts fall
    out.
- **Nesting parts** (Plan → **Nest**): different parts from STEP and DXF files,
  each with its number, are laid out on sheets by their outlines.
  - **Find the best layout** tries many layouts for up to 30 seconds and keeps
    the best.
  - **Shared cuts:** straight edges lie one kerf apart and are cut only once,
    first the lines between the parts, last the frame round the group.
  - Sheet size, margin and turning can be set; small parts also go into
    large openings and are then cut first.
  - What does not fit on a sheet goes on the next. Every sheet is loaded on
    its own and gets a program of its own.
- **Cutting slower** (Setup → Plasma), per material: at corners, in tight arcs
  and at the end of the cut, with height control off. Off by default.
- **Tubes:** a round, square or rectangular tube is clamped in the chuck of
  the rotary axis.
  - **Round tube:** the openings are unrolled; the tube turns under the torch
    while cutting, the torch always straight above it.
  - **Cutting to length:** if the stock is longer than the part, every end it
    reaches beyond is parted all the way round after the openings, a mitred
    end as well. The free end first, the one at the chuck last; then the part
    drops. The rotary axis must be able to turn once round in one go.
    - Round tube: shaped ends as well.
    - Square and rectangular tube: flat ends, in the tube mode only. At the
      corners A turns while the torch follows in Y and Z, straight over the
      surface.
  - **Square and rectangular tube:** each flat side is turned up and its
    openings are cut like the holes of a plate.
  - If an opening lies too close to the jaws, the program names the clamping
    length to use. A part in the chuck that is no tube is refused.
- **Single contours:** every contour is an operation of its own and can be
  switched off. If faces or features are marked, only those are planned.
- **Torch instead of spindle:** the torch is drawn with its nozzle at cut
  height, and the arc is the tool. The torch's Ø and length are set in
  Setup.
- **Checks:** with Plasma there is no machine table, neither in the view nor
  in the checks. The arc may go 0.2 mm through the plate.
- **Program for QtPlasmaC:**
  - plates without Z; QtPlasmaC controls the height
  - the material as a comment in the program header (pierce height, pierce
    delay, cut height, feed, kerf, current)
  - `M3 $0 S1` / `M5 $0` for each cut
  - small holes and slow stretches at reduced velocity (`M67 E3`) with height control off
    (`M62 P2`)
  - tubes in tube mode (`#<tube-cut>=1`): the program probes every pierce with
    `G38.2` and moves to all heights itself. This needs LinuxCNC 2.10 or later
    (development version) and `plasmac.probe-out` connected to
    `motion.probe-input`. For LinuxCNC 2.9 a program without Z can be chosen
    under Setup → Plasma. Do the first run without the arc.

### Laser cutting

- **A process of its own:** planned like plasma cutting (plates, tubes, copies,
  nesting), with its own cut chart, leads and head size under Setup → Laser.
- **Set at the laser:** power, cutting gas, pressure, nozzle, focus and pulse
  frequency are kept per material and written as text into the program header.
  The program does not switch them; that is up to the control or the operator.
- **Engraving:** texts and drawings laid on the plate or wound round a round tube
  or shaft in the chuck, along their lines or filled, with values of their own and in a program of their own.
- **Program for QtPlasmaC:** as for plasma, with closer path blending
  (`G64 P0.05`). On slow stretches the height control stays on, because a
  distance sensor does not depend on the speed.
- The shipped values are examples; find your own with test cuts. Do the first
  run without the beam.

### Project and user interface

- **Project** save and load (`.camproj`): plan, toolpaths, tools, stock,
  material and view. The STEP file is read again in the saved position; if it
  has changed, the program asks.
- **Reload model:** after a change in the CAD the operations go over to the
  new part; a window names what changed, moved, is gone and is new. The
  toolpaths are then calculated again. When the CAD sends the same file once
  more (`cam-develop part.step`), the window that has it open asks
  whether to reload. For another file it asks whether that is a changed state
  or gets a window of its own.
- **Setup window** with machine (including the control the NC program is
  written for), axes, work envelope, safety, fixtures, work offset, display
  and checks. Every parameter explains itself in a tooltip
  over its label.
  - **Setups under a name of your own:** in the window's header, “Save
    as…” saves the settings of the window (machine with axes, control,
    travel limits and plasma, default holder, safety, import, display,
    raster) as `setups/<name>.json` in the data folder. “Load” takes a
    saved setup over, “Delete” asks first. Not included is what belongs to
    the part or the project (sacrificial plate, clamping confirmation, WCS
    origin), nor language and update check.
- **Undo and redo** (Ctrl+Z, Ctrl+Y) for the plan: adding, editing, moving,
  switching off and deleting operations, auto plan, features and setups, up
  to 50 steps. Toolpaths that were removed come back with them when their
  inputs are exactly the same again; otherwise the operation is outdated. Up
  to 500 MB of removed toolpaths are kept, the oldest go first. Stock,
  sacrificial plate, jaws, work zero, material and moving the part on the table
  are undone as well; a confirmed clamping has to be confirmed again then.
  After a change of the machine, the chuck or the pose the part is clamped in,
  older steps can no longer be undone.
- **Command search** (S or Ctrl+K): commands that are not available stay grey
  in the list, with the reason.
- **Browser:** multiple selection of operations with Ctrl/Shift; enable,
  disable, duplicate (the same work once more, for example with a finer
  tool) and delete by right-click. It shows the estimated run time of each
  operation and of the setup and switches to the Setup tab once toolpaths
  were made. In the Model tab a right-click deletes a feature with its
  operations and toolpaths; a text or drawing laid on is opened in its window
  again with **Edit…**. A double click or right click on the stock opens its
  window with the present values.
- **Compute a single toolpath:** right-click on an operation → **Generate
  toolpaths** computes this operation only. Later toolpaths stay as long as
  they still fit, otherwise they are marked as outdated. After a project is
  loaded, or after a change before it, the operations before it are computed
  once as well.
- **Languages:** German and English, chosen in Setup → Language or with
  `CAM_DEVELOP_LANG=en`. The texts are in `lang/de.toml` and `lang/en.toml`,
  built into the program. Files in the `lang` folder of the data folder
  change them without a rebuild: `de.toml` or `en.toml` replaces the texts it
  holds, a file with a new code (e.g. `fr.toml`) is a further language,
  missing texts in English. They are read at start and at every language
  switch; Setup → Language shows what each file gave and saves the built-in
  files as templates.
- **Interface font:** the one of the system's programs: Segoe UI on Windows,
  Noto Sans on Linux. Without it (and on macOS) the built-in font is used.
- **Decimal separator:** number fields take a comma or a point (`12,5` or
  `12.5`), typed or pasted; they show the point.
- **Unit:** millimetres or inches (Setup → Language → Unit). Fields and
  texts show and take lengths in inches, feeds in in/min and cutting speeds
  in ft/min; inside, the program keeps everything in millimetres, so
  projects, tools and setups stay the same. Names you enter (a material
  "S235 3 mm", tool names) and thread names (M8) stay as they are. The NC
  program has its own unit in the machine profile.
- Settings such as clamping length and window layout survive a restart.
- **Updates:** Help → "Check for updates…" asks GitHub for the releases.
  Started as an AppImage, the program downloads the new version, checks its
  SHA-256 and replaces itself; otherwise it points to the release page. The
  check at start can be switched on in Setup → Updates (off by default:
  without being asked the program makes no outside contact). The AppImage
  also carries update information for
  [AppImageUpdate](https://github.com/AppImageCommunity/AppImageUpdate).

---

## Build and run

**Requirements:**

- Rust stable (edition 2024)
- CMake ≥ 3.16 and a C++ compiler
- a GPU driver with Vulkan or OpenGL support for wgpu

On the first build `scripts/build-occt.sh` fetches Open CASCADE 8.0.2 and
builds it statically into `~/.cache/cam-develop/occt-V8_0_2` (this needs
`git`). The first build takes a long time accordingly.

```bash
bash scripts/build.sh                    # release build → ~/.cache/cam-develop/dist/cam-develop
bash scripts/run.sh                      # start
bash scripts/run.sh --open part.step     # start with a file
```

The title bar shows the version: major and minor version from `Cargo.toml`,
followed by the running build number (e.g. `0.7.12`).
Each machine counts on its own; `build-appimage.sh` and
`build-windows-zip.sh` check the number against the GitHub releases before
building. `bash scripts/release.sh <notes.md>` publishes the newest AppImage
built and stops when its number is not above all existing ones (`--check`
only checks). Build artifacts
always go to `~/.cache/cam-develop/`, even if the source code is on a network
drive. Another location only on purpose with `CARGO_TARGET_DIR`.

**Command-line options** (a selection, all in [`src/main.rs`](src/main.rs)):

| Option | Effect |
|---|---|
| `<file>` or `--open <file>` | open a file at startup |
| `--auto-plan` | after loading, create stock, plan and toolpaths |
| `--self-test-import <step>` | check the import without a user interface |
| `--self-test-plan <step>` | import, recognition, plan and toolpaths without a user interface |
| `--camera-view <view>` | initial view |
| `--new-window` | with `--open`: do not hand it to an open window |
| `--auto-exit-ms <n>` | quit after n ms |
| `--record-demo <dir>` | play the workflow by itself and write frames for an animation (`scripts/record-demo.sh`) |

## Usage

**Typical milling workflow** (ribbon tabs in capitals):

1. **Project → Open STEP / DXF…** (also for STL): features are recognized
   during import.
2. **PREPARE:** set stock, work offset, fixtures and tools; once, choose the
   control under Setup → Machine and axes (default LinuxCNC).
3. **PLAN:** Auto-Plan or single strategies, then **Toolpaths**.
4. **CHECK:** look at feasibility, findings and collisions.
5. **SIMULATION:** play the toolpaths with material removal.
6. **EXPORT:** write the NC program, save the project.

**Typical plasma workflow:**

1. Process card left of the ribbon → **Plasma**.
2. **Setup → Plasma:** check the cut chart and choose the material.
3. **Project → Open STEP / DXF…**: for a DXF choose the sheet from
   the cut chart.
4. **PLAN:** **Copies** (for several parts), then **Plan the plate** and
   **Toolpaths**.
5. Watch the **SIMULATION**, then **EXPORT:** write the program for
   QtPlasmaC.

**Setting up tubes on the rotary axis:**

1. In LinuxCNC the rotary axis is a true angular axis (A, B or C, in degrees),
   not a linear axis scaled to the circumference.
2. **Setup → Machine and axes:** enter the rotary axis and the chuck. If it
   turns the wrong way, choose **reversed** here. The travel limits always
   hold for the angle the control gets, also when the axis is reversed.
3. **Setup → Plasma → Tubes on the rotary axis:** tube mode for LinuxCNC 2.10
   and later, otherwise "Height by QtPlasmaC" (a stopgap only: with an angular
   axis the QtPlasmaC manual requires Z in the program).
4. For the tube mode connect `plasmac.probe-out` to `motion.probe-input` in
   the HAL file. If that input is already taken, by a touch probe for example,
   combine both signals with `or2`.
5. Do the first run without the arc and check the probing, the heights and the
   direction of rotation.

**Mouse in the viewport:**

| Input | Effect |
|---|---|
| right-drag | rotate the view |
| right-click on a part | menu of the part, as in the browser (role, plan only this part, remove) |
| middle-drag | pan |
| mouse wheel | zoom towards the mouse pointer |
| click | select face/feature; Ctrl or Shift extends the selection |
| click on an edge | select an edge chain (with Alt single edges, for chamfers); it waits under "Selection" in the browser until you take it over or plan an operation for it |
| click on an engraving laid on | mark it; it gets a frame with handles |
| left-drag on the engraving | move it, round a tube as well |
| left-drag on a handle | change its size: in proportion at the corners, one way only at the sides |
| left-drag on the part | move the workpiece on the table; of several arranged parts only the one grabbed |
| Shift + left-drag on the part | move all parts together |
| left-drag beside the part | draw a frame and mark features; Ctrl or Shift extends the selection |
| click / drag on the chuck | turn the rotary axis (see Simulation) |

**Keyboard** (only when no input field is active):

| Key | Effect |
|---|---|
| S, Ctrl+K | command search |
| Space | play / pause |
| Home / End | start / end of toolpath |
| ← / → | segment back / forward |
| `[` / `]` | previous / next program stop |
| `,` / `.` | previous / next tool change |
| Ctrl+F | search in the operation and setup windows |
| Esc | finish aligning the chuck |

## Data

- **Tool table and settings:** `~/.config/cambene/`
- **App data** in the same folder: `tools` (tool and holder libraries),
  `fixtures` (table, chuck and vise jaw as STEP), `lang` (own texts and further
  languages), `posts` (post processors as JavaScript), `standard` (tools and holders a new
  installation starts with; a table you changed stays). At start the program makes missing folders and compares them
  with `appdata/manifest.json`: with the update check on, the manifest on
  GitHub, else the built-in one. Missing files and newer versions are
  offered for download; each file is checked against its SHA-256. A file is
  only replaced while it is as installed (`.installed.json`); files you
  changed stay.
  **Help → Load app data…** runs the same comparison at any time, always
  against the manifest on GitHub; with nothing to load it says so in the
  status bar.
- **Cache:** `~/.cache/cam-develop/`

`bash scripts/userdata.sh save` and `restore` back up tools and settings to
`userdata/` in the repository and restore them from there.

### Own post processor

1. Copy a shipped file in `~/.config/cambene/posts` under a new name,
   for example `grbl.js` to `my_mill.js`. With a new name, updates of the
   app data leave it alone. `linuxcnc.js` describes every event and its
   fields, `grbl.js` shows rewriting and refusing.
2. Adjust `description` (the name in the choice) and `capabilities` at the
   top: `manualToolChange`, `m6`, `lengthOffset`, `drillCycles`, `arcs`,
   `rigidTapping`, `floatingTapping`, `rotary`, `simultaneous`,
   `decimalPoint` (every coordinate and feed must carry a point),
   `dwellMilliseconds` (`G4 P` in milliseconds),
   `maxLineLength` (0 = no limit) and for plasma `plasma: true`.
3. Write a function `on…(e)` for each event, such as `onRapid(e)`,
   `onToolChange(e)` or `onEnd(e)`. `e.raw` is the line of the checked
   program; `writeln(e.raw)` passes it on unchanged. Instead of single
   functions, `onEvent(e)` takes all of them (`e.type` names the event).
   `onOpen(program)` and `onClose(program)` run at the start and the end;
   `program` holds the machine, the retract height, the rotary axis and
   the operations with their tool and work offset. For a machine set to
   inches (`program.unit` is `"inch"` instead of `"mm"`), every length and
   feed the script sees is in inches already, `e.raw` too.
4. Helpers: `writeln(text)`, `fixed(value, decimals)` (no "-0"; in an
   inch program 3 or 4 decimals become 5),
   `trim(text)` (trailing zeros dropped), `ascii(text)` (printable
   characters only, no parentheses) and `refuse(reason)`, which refuses the
   export with the reason. A missing function for an event refuses the
   export as well.
5. Setup → Machine and axes → Control: the file shows up in the choice
   after a few seconds, with what it can do. An error in the script is
   shown there.

Example: comments with a semicolon instead of parentheses.

```js
function onComment(e) { writeln("; " + e.text); }
```

What the script writes is read back at export and compared with the
checked program (see [NC export](#nc-export-linuxcnc-and-other-controls)).
If a move differs or a block is missing, there is no export but a message
with the line.

## Development

| Path | Contents |
|---|---|
| `src/cad` | Open CASCADE binding, STEP import (separate process), STL and DXF import, tessellation |
| `src/cam` | features, planning, strategies, toolpaths, material removal, checks, export (`linuxcnc_post.rs`, `nc_program.rs`; post processors, events and read-back in `nc_post/`) |
| `src/geometry` | geometry types, tolerances and calculation helpers without the CAD kernel, including rounding that is the same on every system (`portable.rs`) |
| `src/scene` | scene graph, independent of CAD kernel and graphics |
| `src/renderer`, `src/viewport` | wgpu rendering, camera, picking |
| `src/ui`, `src/app` | user interface (egui), state, commands |
| `lang` | user interface texts per language |
| `appdata` | app data for download (`tools`, `fixtures`, `lang`, `posts`, `standard`) and its manifest; after a change run `bash scripts/appdata-manifest.sh` |

**Tests:** Open CASCADE is process-global, so every test runs in its own
process:

```bash
bash scripts/test.sh                  # one after another
bash scripts/test-parallel.sh -j 8    # in parallel, one process per test
```

Both scripts take filters like `cargo test`. Test data and the test models the
tests need are in [`testdata/`](testdata/); where they come from is described
in [`testdata/SOURCES.md`](testdata/SOURCES.md). After a push to `main` all
tests also run on GitHub, in eight groups side by side
([`tests.yml`](.github/workflows/tests.yml)).

---

## What the program cannot do

| Area | Not possible |
|---|---|
| Processes | turning with a lathe tool, wire EDM, bending |
| Axes | 5-axis milling, a second rotary axis |
| Milling | undercuts; 3D roughing with a tilted tool axis; planning touching bodies together |
| Tapping | left-hand threads, tapered threads (thread milling can do both) |
| Plasma | bevels and other cuts with a tilted torch; shaped ends on square and rectangular tubes; moving nested parts by hand |
| Import | IGES, OBJ, native CAD formats, DXF as a 3D model; recognizing holes and pockets in open or very fine STL meshes; reading fits (H7) from STEP |
| NC export | plasma programs in inches, cutter compensation (G41/G42) except to adjust the size with LinuxCNC, Fanuc and Haas |
| Platform | Macs with an Intel processor (no ready-made program); macOS on Apple chips is experimental |

The program blocks uncertain toolpaths on purpose instead of writing them out.
All limits in detail are in [`docs/LIMITATIONS.md`](docs/LIMITATIONS.md).

---

## License

The project's own code is licensed under the **Apache License 2.0**, see
[`LICENSE`](LICENSE). Anyone who distributes the program or works based on
it must include the [`NOTICE`](NOTICE) file with the attribution
("Copyright 2026 Gernot Lenz") and make it visible (section 4 d of the
license). Modified files must be marked as modified.

The models in `assets/` are original geometry and are also licensed under
Apache-2.0 (see [`assets/SOURCES.md`](assets/SOURCES.md)).

### Third-party components

| Component | License | Note |
|---|---|---|
| [Open CASCADE Technology](https://dev.opencascade.org/) 8.0.2 (through `opencascade` and `opencascade-sys` from the fork [gerrylenz/opencascade-rs](https://github.com/gerrylenz/opencascade-rs/tree/occt-8), branch `occt-8`) | LGPL-2.1 with OCCT exception | linked **statically**, see below |
| [`clipper2-rust`](https://github.com/larsbrubaker/clipper2-rust) (Rust port of [Clipper2](https://github.com/PolyClipping/Clipper2)) | BSL-1.0 | polygon offsets |
| egui default fonts (`epaint_default_fonts`) | OFL-1.1, Ubuntu Font Licence | embedded in the binary |
| single-line fonts for engraving: Relief SingleLine, EMS, Twin Sans, Hershey (in `assets/fonts/single_line/`) | OFL-1.1, Hershey fonts licence | embedded in the binary; authors and sources in [`assets/SOURCES.md`](assets/SOURCES.md) |
| tools and colour palette for drawing the icons (in `third_party/`) | MIT or Apache-2.0 | license texts in the folder; the icons themselves are original work |
| [`boa_engine`](https://github.com/boa-dev/boa) (JavaScript engine of the post processors) | MIT or Unlicense | linked into the binary |
| Mozilla root certificates ([`webpki-roots`](https://github.com/rustls/webpki-roots), for the update check) | CDLA-Permissive-2.0 | embedded in the binary |
| other Rust crates (egui, wgpu, glam, serde, spade, …) | MIT, Apache-2.0, Zlib, BSD, ISC, Unicode-3.0, CC0 | full list via `Cargo.lock` |

**Open CASCADE and the LGPL:** because OCCT is linked statically into the
binary, anyone who distributes a finished binary must allow the recipients to
relink it against a modified OCCT version. The open source code makes this
possible here. The LGPL-2.1 license text and the OCCT copyright notice must
also accompany the distribution. Plain use and the source code carry no
additional obligation.

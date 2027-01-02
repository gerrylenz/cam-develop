# CAMbene – Manual

[Deutsch](ANLEITUNG.md) · **English**

This manual first explains every setting in the setup. Then it leads from
starting the program to the finished NC program.
It shows two main examples:

- a rectangular part: `testdata/feature_gallery.step`
- a round part on the 4th axis: `testdata/stl/rundstab_berlin.stl`

Both files are in the repository in the folder `testdata`.

> **Important:** The program is under development. Check every NC program
> before it runs on a real machine. Look at it in the simulation. Make the
> first run above the part and with a low feed.

---

## Contents

1. [The setup: every setting explained](#1-the-setup-every-setting-explained)
2. [What the program does](#2-what-the-program-does)
3. [Install and start](#3-install-and-start)
4. [The first start after a new installation](#4-the-first-start-after-a-new-installation)
5. [The program window](#5-the-program-window)
6. [Set up once: machine and tools](#6-set-up-once-machine-and-tools)
7. [Example 1: a rectangular part](#7-example-1-a-rectangular-part)
8. [Example 2: a round part on the 4th axis](#8-example-2-a-round-part-on-the-4th-axis)
9. [Example 3: a relief](#9-example-3-a-relief)
10. [Reading the NC program](#10-reading-the-nc-program)
11. [Saving the project and starting over](#11-saving-the-project-and-starting-over)
12. [When something does not work](#12-when-something-does-not-work)
13. [Where the files are](#13-where-the-files-are)

---

## 1. The setup: every setting explained

Click **Setup** at the top. A window opens. The pages are on the left, in
three groups:

- **Machine:** Machine and axes, Plasma, Laser, Default holder, Work envelope,
  Safety
- **Part:** Fixturing and spoilboard, Work offset (WCS), Placement on import
- **Display and checks:** Display, Simulation (grid), Checks and diagnosis,
  Rest material and export, Language, Updates

The settings of the chosen page are on the right. A change applies at once.
The program also remembers it for the next start. Move the mouse over a field
and a note with more text appears.

Many settings change the toolpaths. A message at the bottom then says so, for
example "calculate the toolpaths again". In that case calculate the toolpaths
again.

### 1.1 Setups under a name of your own

At the top of the window you can save all settings under a name. This helps if
you have several machines.

- **Saved setups:** list of the saved setups.
- **Load:** takes over the chosen setup. The present settings are replaced.
  Save them first if you still need them.
- **Save as…:** saves the present settings under a name. If the name exists
  already, the old setup is replaced.
- **Delete:** deletes the chosen setup. The program asks first.

Saved are: the machine with axes, control, travel limits and plasma, the
default holder, the safety settings, the placement on import, the display and
the grid. Not saved are: spoilboard, confirmation of the fixtures, work
offset, language and update search. The setups are files in the folder
`setups` of the data folder.

### 1.2 Machine and axes

Here you describe your milling machine. These values determine the cutting
data, the NC program and the collision check.

**Name and spindle**

- **Name:** the name of the machine. It is for display only. It also appears
  in the tool table.
- **Spindle speed from … to:** the lowest and the highest speed of the
  spindle. If the program calculates a speed outside this range, it takes the
  limit.
- **Power:** the rated power of the spindle in kW. It determines how much
  material may be removed per minute. The stepdown of all milling operations
  follows from it. 0 means: unknown.
- **Efficiency η:** the share of the power that reaches the cutting edge. The
  rest is lost in motor and drive. Usable is power × η. 0.8 is usual.
- **Torque:** the highest torque of the spindle in Nm. If a cut needs more,
  there is a warning. 0 means: no check.
- **Spin-up:** waiting time after switching the spindle on until it has
  reached its speed. The NC program writes `G4 P…` after `M3`/`M4` for it.
  0 means: do not wait.
- **Stiffness:** how stiff the frame of the machine is, in percent. The
  program first calculates the stepdown from the full power. Then it lowers it
  to this share. Feed and chip thickness stay the same.
  - 100 %: values for industrial machines. Adaptive clearing with 15 % of the
    tool Ø sideways. Drilling with the cutting speed from the table.
  - below 100 %: values for gantry machines. Adaptive clearing with 10 % of
    the tool Ø sideways. Drilling 25 % slower.

**Control and NC program**

- **Control:** the post processor. It writes the NC program for your control.
  Supplied are LinuxCNC, Fanuc, Haas, Heidenhain, Grbl 1.1, grblHAL, FluidNC,
  Mach3, Mach4 and UCCNC. They are JavaScript files in the folder `posts`.
  Files of your own in that folder appear in the list too.
  - Below the choice it says what the control can do. What it cannot do, the
    program switches off or blocks with a reason.
  - The program reads every output back. It must do exactly the same as the
    checked program. Otherwise the export is blocked.
  - `G53` requires that the machine is homed.
  - **Heidenhain** gets Klartext in a file ending in `.h`. For this, set the
    tool change to M6 with `G43 H…` and the unit to millimetres. Set the zero
    point on the control in the preset table: G54 is line 1, G55 is line 2 and
    so on up to G59 in line 6. The retract moves with `M91` to the retract
    height from the setup. Check that this height is at the top on your
    machine.
- **Settings for …:** some controls have settings of their own, for example
  Fanuc, Haas and Heidenhain: program number, block numbers, end position and
  more. They are right below the control. **All to default** resets them.
  They are off as supplied.
- **Unit of the NC program:** millimetres or inches. This concerns only the
  file written. Planning and checking are always in millimetres. For inches
  the program converts: distances with 5 decimal places, feed in inches per
  minute. Plasma stays in millimetres. The unit of the display is set under
  **Language**.

**Tool change**

- **Tool change:** how the NC program changes tools.
  - "Manual: stop, clamp the tool, touch off Z": the program stops with `M0`.
    A message names the next tool. You clamp it and touch off Z. This is the
    default.
  - **Length sensor:** only with "Manual" and only for LinuxCNC. With the tick
    "Measure the tool length on the sensor" the program measures every tool
    itself after it is clamped. It is off as supplied. Everything about it is
    in [6.3](#63-measuring-the-tool-length-on-the-sensor).
  - "M6 tool change": the program writes `T… M6`. The length comes from the
    tool table of the control.
- **Command:** only with M6. An M code of your own instead of `M6`, for
  example `M106` for your own changing macro. It stands behind the T number:
  `T5 M106`. Empty means: `M6`.
- **Tool length:** only with M6. "Write G43 H… after M6" writes the length
  offset after every change. Switch it off if the M6 of your control sets the
  length itself (remap). How M6 and a tool length sensor work together is in
  [6.4](#64-measuring-with-m6-and-your-own-measuring-macro).

**Arcs and drilling**

- **Arcs:** "Write circles and helices as G2 / G3". The program gets shorter
  and the movement smoother. An arc deviates from the toolpath by 0.007 mm at
  most. Off: many short `G1`. Off as supplied.
- **Drilling cycles:** "Write drilling as G81 / G83". `G81` drills in one go,
  `G83` drills deep holes with chip breaking. Off: single `G0`/`G1`. Off as
  supplied. With LinuxCNC, `G83` moves back between the pecks to
  `G83_PECK_CLEARANCE` from the INI file. This value must be greater than 0
  and smaller than the peck.
- **Centre drilling:** "Centre drill before drilling". The auto plan then puts
  an operation with the centre drill before the drilling. It goes in with
  the pilot and 0.5 mm of the cone, which is enough to keep the drill from
  wandering. Without a pilot the cone becomes as wide as the hole, at most as
  wide as the tool. The tip does not go deeper than the hole. You can enter
  another depth in the operation. Holes that are milled out are not centred. Applies to
  the next planning.
- **Outer contour:** when the outer contour of the part is milled. As long as
  it is missing, the part sits firmly in the stock.
  - "After drilling": all holes of the setup are drilled first, then comes the
    outer contour. After that follow threads, engravings, 3D finishing and
    chamfers. This is the default.
  - "At the very end": the outer contour comes after all other operations.
    Only the chamfers follow it, because they need its finished edge.
  - "Free": no rule. The outer contour takes its place by its kind, that is
    after the pockets and before drilling.

  The order changes at once, without a new plan. Calculate the toolpaths again
  afterwards. The rule also applies if you change the order by hand.
  Independently of this, every hole is drilled first and only then reamed or
  threaded.
- **Tapping:** how threads are tapped.
  - "Spindle encoder (G33.1)": rigid tapping.
  - "No encoder, floating tap holder (G1 / M4)": in with `G1`, reverse the
    spindle with `M4`, out with `G1`.
  - "Not set": no threads are tapped. The auto plan then refuses tapping.

**Spindle interface**

- **Spindle interface:** the tool mount of the spindle, for example ISO 20,
  SK 30 or ER directly in the spindle. It determines which holders from the
  catalogue fit. It also determines the contour above the holder for the
  collision check.
- **Flange/collar measured on the holder:** appears only if there is no
  manufacturer's drawing for the interface. Without a measurement the program
  uses assumed sizes. Measure the holder then and enter:
  - **Flange Ø:** the outer diameter of the flange.
  - **Flange thickness:** the thickness along the spindle axis.
  - **Spindle face → flange:** the distance from the contact face of the
    spindle to the flange.

**Axes**

- **Count:** 3 linear axes or 4 (X/Y/Z and one rotary axis). With 4 axes the
  section **Rotary axis** appears below. Plan again after a change.
- **Retract (G53 Z):** the machine height to which the tool moves before every
  tool change and before every rotation. On LinuxCNC usually 0, which is right
  at the top.

**Rotary axis** (only with 4 axes)

- **Axis:** about which linear axis the rotary axis turns: A about X, B about
  Y or C about Z. "not set up" means: the axis is there but is not used. This
  is the default.
- **Travel limits:** "limited" with **from** and **to** in degrees, for
  example because of cables. Or "turns endlessly".
- **Axis centre:** whether you know where the rotary axis lies in the zero
  point G54.
  - "known (in G54)": enter **Centre X/Y/Z**, a point on the axis. Then one
    zero point applies to all rotary positions. The program converts.
  - not known: every rotary position has its own zero point. You touch off
    again after every rotation.
- **Direction:** "reversed" if your axis turns against the right-hand rule.
  The rule: the thumb points in +X (for A). A positive rotation goes in the
  direction of the fingers. If in doubt, check this without a part.

**Chuck / axis position** (only with 4 axes)

- **Jaw chuck entered:** switch it on if a jaw chuck sits on the rotary axis.
  Only then can you clamp a part on the 4th axis. The chuck then also counts in
  the collision check. A K11-100 is typical. Measure your chuck all the same.
- **Axis height above table:** how high the centre of the axis is above the
  table surface. It is in the data sheet of the dividing head.
- **Position across the axis:** how far the axis is from the table centre,
  measured across it.
- **Chuck face:** where the front face of the chuck lies along the axis,
  measured from the table centre.
- **Chuck Ø:** the outer diameter of the chuck. The jaws do not reach further
  than this either.
- **Chuck length:** the length of the chuck body behind the face.
- **Jaw protrusion:** how far the jaws stand out in front of the face.
- **Chuck model:** the 3D model of the chuck for display and collision.
  **Default** is the supplied K11-100. With **Chuck STEP…** you choose a file
  of your own. Its axis must point in +X, the face must be at X 0.
- **Chuck position:** **Align chuck** shows arrows on the chuck. With them you
  move it until it matches the real one. Grid 1 mm, with Shift 0.1 mm.
  **Esc** or **Done** ends this. Otherwise the chuck is fixed like the table.
- **Clamp:** the M command that clamps the rotary axis before milling, for
  example `M64 P0`. Empty means: no clamping.
- **Unclamp:** the M command that releases the clamping before turning, for
  example `M65 P0`.
- **Output:** "NC program outputs the rotary axis". The program writes the
  movements of the rotary axis. Off: you turn the axis by hand to the positions
  shown.
- **Clamped length:** how far the part sits in the chuck, in mm. 0 means: as
  far as the jaws stand out.
- **Clamp part:** "other end into the chuck" turns the part round. The other
  end then goes into the jaws.

Fixtures on the rotary axis turn with the part. Table, work envelope and
spoilboard do not turn.

**Machine table** (only for milling)

- **Table model:** the 3D model of the table. **Default** is `tisch.step` from
  the folder `fixtures`. With **Table STEP…** you choose a file of your own.
  It is copied to the folder `fixtures`. If the file is missing, the program
  shows a plain plate.
- **Table size:** length in X, width in Y and thickness. Display and collision
  check use it. **Size from the file** takes the size of the model.

The front left table corner lies at X0 Y0 Z0 at the bottom. The T slots count
as solid material in the collision check.

### 1.3 Plasma

This page applies only if the process Plasma is chosen on the card to the left
of the tabs. There is no machine table for plasma.

**Cut chart**

- Each line is a material with the values from the cut chart of your torch:
  material, thickness, kerf, feed, pierce height, pierce delay, cut height and
  current. The toolpath is offset by half the kerf so that the part comes out
  to size.
- **The dot on the left** chooses the material used for planning.
- **Add line** and **Delete line** change the chart.
- Pierce height, pierce delay and cut height go into the program. QtPlasmaC
  then controls the height with the THC.

**Cut slower** (per material)

All values are a share of the cutting feed. 100 % means: off. The THC is off in
these places. Otherwise it would lower the torch.

- **At corners … % from … °:** from this change of direction a place counts as
  a corner. Cutting is slower there so that the corner stays sharp. **before**
  and **after** say how many mm before and after the corner.
- **In tight arcs … % up to radius:** arcs up to this radius are cut slower.
- **At the end of the cut … % on the last … mm:** cutting is slower at the end
  so that the cut closes cleanly.

**Lead-in and lead-out**

- **Lead-in arc:** the radius of the quarter circle. The torch pierces in the
  scrap and moves onto the contour in an arc. In holes the arc gets smaller
  until it fits.
- **Lead-out arc:** the radius at the end of the contour, for outer contours
  and square holes. 0 means: none.

**Small round holes**

- **Up to Ø:** round holes up to this diameter are cut in a special way.
  QtPlasmaC uses 32 mm.
- **Velocity:** the feed in these holes as a share, without THC. QtPlasmaC uses
  60 %.
- **Over cut:** at the end of the circle the torch goes off and keeps moving
  this far. This closes the hole cleanly. QtPlasmaC uses 4 mm.

**Torch**

- **Torch (Ø):** the diameter of the torch body.
- **Length:** the length of the body up to the mount.

The torch model for display and collision is made from these.

**Control**

- **Post processor:** the file that writes the plasma program. QtPlasmaC is
  supplied. Here too the output is read back.

**Tubes on the rotary axis**

- **Tube mode (LinuxCNC 2.10 and later):** the program probes every pierce with
  `G38.2` and moves all heights itself. The THC is off. In the control,
  `plasmac.probe-out` must be connected to `motion.probe-input`.
- **Height by QtPlasmaC (LinuxCNC 2.9):** no Z in the program, as for plates.
  QtPlasmaC does not provide for this on tubes. Check it without the arc first.

### 1.3 b Laser

This page applies if the process **Laser** is chosen on the card to the left of
the tabs. Planning works as for plasma: plates and tubes, copies and nesting.
But the laser has its own cut chart and its own lead-in values. The values for
plasma are not affected.

- **Cut chart:** as for plasma, with **Power** in percent instead of current.
  The line supplied is only an example. You find the right values with test
  cuts, the kerf too.
- **Set at the laser:** cutting gas, pressure, nozzle, focus and pulse
  frequency of the chosen material. 0 Hz means continuous wave. For the focus,
  minus means: inside the sheet.
- **The program does not switch these values or the power.** They stand as text
  in the program header. You have to set them at the laser, or your control
  does it.
- **Small round holes** and **Cut slower:** as for plasma, but the height
  control stays on. The distance sensor also measures correctly at slow speed.
  The power is only reduced there if your control couples it to the speed.
- **Laser head:** width and length for display and collision. Measure your head
  and enter the values.
- **Control:** the program is written for QtPlasmaC, with `M3 $0 S1` for beam
  on and `M5 $0` for beam off. QtPlasmaC must be set up for a laser source and
  a distance sensor.

**Engraving with the laser**

1. Under SHAPES, lay on a **Text** or a **Drawing** and choose **Engrave**.
   **Follow the lines** moves exactly on the lines, **Faces** fills the
   lettering with closely spaced lines.
2. Under Setup → Laser → **Engrave**, enter the values for the material: line
   width, feed, power, height, focus and gas. Try them on a piece of scrap. How
   deep the engraving gets depends on power and feed.
3. Under PLAN choose **Plan**, then engraving and cutting are both planned.
   With **Engrave** only the engraving is.
4. On export the program asks for two files if both are planned: one for
   engraving and one for cutting. Run the engraving first, then reset the laser
   and run the cutting program. The zero point stays.

Between the lines the head stays at engraving height, only the beam goes off.
It lifts if the stock stands higher than the engraved face. On plates and when
exporting for 2.9 there is no Z in the program: there QtPlasmaC decides whether
the head lifts between the lines.

**Engraving round a tube or a shaft**

1. Clamp the part in the chuck under PREPARE with **On 4th axis**. Create the
   stock without allowance, because the engraving is on the surface of the
   part.
2. Under SHAPES lay on the text or the drawing, choose **Engrave** and **Wind
   round the mantle**. The view shows the mantle unrolled.
3. Under PLAN choose **Engrave** and then **Toolpaths**. The rotary axis turns
   every place to the top, under the laser head.

In tube mode (LinuxCNC 2.10) the program probes the surface at the beginning
and again when a line starts more than 10 mm from the last probing. When
exporting for 2.9, QtPlasmaC controls the height.

Square tubes in the chuck and other curved faces are not engraved.

After changing between plasma and laser you have to plan again, because kerf
and feed are different. Old toolpaths are not exported.

Run every new program without the laser beam first. Emergency stop and safety
door must switch the laser off through the wiring, not through the program.

### 1.4 Default holder

- **Default holder:** the holder for all tools that have no holder of their
  own. The program uses it to calculate length, stickout and collision. The
  list shows the holders from the catalogue that fit the **Spindle interface**
  of the machine. Holders of your own come from a Fusion library, through the
  tool table with **Import…**.
- If no stickout is entered for the tool, the program uses the shortest one.
  The holder then sits right above the cutting edges. On the machine, clamp the
  tool at least this long, never shorter.

**Spindle housing** (only with ER directly in the spindle)

- **Housing Ø:** the outer diameter of the spindle housing at the bottom.
- **Nut → housing:** the distance from the top of the collet nut to the bottom
  of the housing.
- **Housing length:** this much of the housing counts in the collision check.

The collision check then uses collet nut, spindle nose and housing.

### 1.5 Work envelope (soft limits)

Here you enter how far the machine can travel.

- **check:** the program checks the toolpaths against the travel range.
- **show envelope:** the work envelope appears in the view as a box.
- **Machine zero:** where the zero point of the machine lies (X0 Y0 Z0 in
  `G53`). It is measured from the front left table corner, Z from the underside
  of the table. An example: the tool tip stands exactly on this corner. The
  machine shows X = a there. Then you enter −a. Without an entry the corner
  itself applies. For plasma the same applies to X and Y, with the length and
  width of the table entered for milling. There is no table height there: Z
  counts from the support of the plate. Without an entry the table centre
  applies for plasma.
- **X from / to, Y from / to:** the smallest and the largest travel of the tool
  tip, as the control shows it.
- **Z to:** the greatest height of the tool tip above the machine floor.
- **Limits:** shows the work envelope as it is checked.

Without an entry the export does not check the work envelope. A note then stands
in the NC program. With an entry the export blocks toolpaths that leave it. The
stock does not move the work envelope.

### 1.6 Safety

**Safe height (safe Z)**

- **active:** sideways rapids run at least at this height, between the
  operations and between the cuts of one operation. If the **Clearance** of an
  operation (page **Heights**) is greater, that one applies. Switched off, only
  the clearance of the operation applies. Calculate the toolpaths again after a
  change. Not for plasma and not for operations with a turning axis.
- **show plane:** shows the height as a plane in the view.
- **Height:** the Z of the safe height in the work offset.
- **Offset above stock:** the same value, measured from the top of the stock.
  If you change one of them, the other follows. The offset stays: it also
  applies to the next stock and after a restart.
- **from stock:** sets the height back to the top of the stock plus **Offset
  above stock**.

**Entry from outside**

- **Clearance:** the edge of the tool stays this far away from the stock before
  the tool goes straight down beside it. Without a value of your own the
  program uses 1 × tool Ø. With **own value** you enter a size. This applies to
  all strategies. Calculate the toolpaths again afterwards.

**Display**

- **Keep-outs:** shows areas no tool may enter.
- **Islands:** shows material that is left standing.
- **Uncertain regions:** shows places the program could not judge reliably.

After a new installation **Keep-outs** and **Islands** are switched off. The
program remembers what you set here.

All three belong to the chosen operation and appear as soon as its toolpath is
calculated. In the **SIMULATION** tab they are hidden so that they do not cover
the part and the cutter.

### 1.7 Fixturing and spoilboard

**Stock bottom**

- **Through features:** shows how many operations do not go all the way through.
  The reason is the allowance of the stock below the part.
- **Stock bottom flush:** the stock has no allowance at the bottom. Choose this
  only if the real stock is like that. Calculate the toolpaths again
  afterwards. Usually you then also add a spoilboard.

**Spoilboard**

- **Status:** says whether a spoilboard is needed. It is needed if a toolpath
  reaches the underside of the stock. Without a board the tool would cut into
  the table.
- **Add (MDF 10 mm):** puts a board under the stock.
- **Thickness:** the thickness of the board.
- **Margin:** how far the board stands out beyond the stock all round.
- **Margin 0:** appears if the board hits fixtures. The board then becomes as
  large as the stock.
- **Remove:** takes the board away again.

Calculate the toolpaths again after every change.

**Fixtures**

- **In the work area:** how many fixtures stand in the work area. You create new
  ones in the PREPARE tab under **Jaws**.
- **Confirmation:** with this you confirm that the fixtures on the machine stand
  as shown in the view. It is optional. The date then stands in the NC program.
  The export does not depend on it. Any change to stock, fixtures or setup
  cancels the confirmation.

### 1.8 Work offset (WCS)

- **X, Y, Z:** the position of the work offset in world coordinates. All
  toolpaths and the NC program refer to it. On the machine this is `G54`.
- **Zero:** sets the work offset to the world zero point.

The fields appear only if the work offset is shown in the view (Setup → Display
→ Work offset (WCS)). Usually it is easier to set the zero point in the PREPARE
tab.

### 1.9 Placement on import

- **Lay on the middle of the table on import:** a new part is placed with its
  centre on the table centre. Its underside lies on the table. Features and zero
  point move with it. Off: the part stays at the coordinates from the file. This
  makes sense if it is already drawn in machine coordinates.

### 1.10 Display

This page only changes what you see. Toolpaths, rest material and checks stay
the same.

**Tool**

- **Tool:** the tool at the current position, shaded.
- **Holder:** the holder above the cutting edges.
- **Wireframe:** the outline of the tool as lines.

**Stock and rest material**

- **Stock frame:** the outline of the stock.
- **Frame when rest is empty:** shows the outline when hardly any material is
  left.
- **Rest material:** the material that still stands after the toolpaths.
- **Fine rest material:** finer columns and smoother walls. Off is faster with
  large stock.
- **Target/actual colours:** green is finished. Yellow to orange is too much
  material. Red means: the part is damaged.

**Machine and setup**

- **Machine table:** the table under the stock.
- **Fixtures:** the jaws in the work area.
- **Work offset (WCS):** the axes of the work offset.

**Toolpath**

- **Progress:** the part of the path already run has another colour.
- **Feed colours:** the path is coloured by the feed F.
- **Program stop (M0/M1):** marks at the program stops.
- **Tool change:** marks at the tool changes.

**Checks and collision**

- **Collisions:** confirmed collisions in red.
- **Collision zone:** the outline of the obstacle that was hit.
- **Uncertain spots:** places that could not be checked reliably.
- **Tight clearances:** near misses in yellow or orange.
- **Critical segments:** pieces of the path with a finding are highlighted.
- **Scan markers:** hits of the toolpath check.
- **Target/actual points:** deviations as points: rest, gouge, stock.

**Computation grid (diagnosis)**

- **Height-field grid, voxels, octree:** show the computation grids of the
  program. You need this only for troubleshooting.

### 1.11 Simulation (grid)

- **Resolution:** how finely the program calculates the rest material, in mm per
  cell. Finer shows smaller rests but takes longer. There are at most 128 cells
  per axis. If you ask for finer, it says "capped" there.
- Below are figures about the grid: cell size, how much is removed and how much
  is left.

### 1.12 Checks and diagnosis

This page shows findings. You do not set anything here.

- **Collision diagnosis:** shows every collision found, one by one. **Next**
  jumps to the next one. For each it says: type, source, operation, tool, part
  hit, position, toolpath segment, distance and penetration depth.
- **Tool assembly:** with which holder the tool is calculated.
- **Figures:** figures of the last check.

### 1.13 Rest material and export

- **Compare:** compares the rest material with the part from the STEP file. It
  shows three volumes in mm³: rest (too much material), gouge (too much milled
  away) and stock− (stock too small). If the toolpaths change, it says
  "outdated" there. Then click again.
- Below is the state of the export: whether it is released and which obstacle is
  in the way.

### 1.14 Language

- **User interface:** the language of the user interface and of the texts in
  the NC program. It applies at once. At the first start the language of the
  system applies. Messages already created stay in the old language until they
  are created again.
- **Unit:** millimetres or inches for fields and texts. With inches, feeds are
  in inches per minute and cutting speeds in ft/min. Thread names such as M8
  stay. An STL is also read in this unit, because it does not store one itself.
  Internally the program calculates in mm. The unit of the NC program is set
  under **Machine and axes**.
- **Comma or point:** in number fields you can enter decimals with a comma or a
  point (`12,5` or `12.5`). The point is always displayed.
- **Language files:** in the folder `lang` of the data folder you can put texts
  of your own. A file `de.toml` replaces the texts it contains. A file with a
  new code, for example `fr.toml`, is a new language. Missing texts then appear
  in English. The list shows which files were read.
- **Reload:** reads the language files again now, without a restart.
- **Save templates:** writes the built-in texts (`de.toml`, `en.toml`) to the
  subfolder `templates`. You can make files of your own from them.

### 1.15 Updates

- **Check for updates at start:** at the start the program asks GitHub for a new
  version. github.com sees your IP address when it does. A window appears only
  if there is a new version. Off as supplied.
- To search by hand, use **Help → Check for updates…**. The AppImage then
  replaces itself. Before that it checks the checksum of the new file.

---

## 2. What the program does

CAMbene is a CAM program for milling machines, plasma cutters and laser cutters.
Up to version 0.7.96 it was called cam-develop. At the first start it copies
tools and settings from there to the folder `~/.config/cambene`; the old folder
`~/.config/cam-develop` stays and is no longer used.
This manual covers milling.

The course is always the same:

1. You load a model (STEP, STL or DXF).
2. The program recognizes what has to be machined on the model. This includes
   pockets, holes, slots and flat faces. They are called **features**.
3. You define the stock and the zero point.
4. The **auto plan** chooses a machining method and a tool for each feature.
   Each of these is called an **operation**.
5. The program calculates the **toolpaths**. These are the ways the tool moves.
6. The program checks the toolpaths. You look at them in the simulation.
7. The program writes the **NC program** (G-code) for your control.

One principle applies everywhere: if the program cannot say for certain that a
toolpath is all right, it blocks it. It then gives the reason.

---

## 3. Install and start

The program runs on Linux (x86_64). Download the file `CAMbene-x86_64.AppImage`
from the [release page](https://github.com/gerrylenz/cambene/releases/latest).

Make the file executable and start it:

```bash
chmod +x CAMbene-x86_64.AppImage
./CAMbene-x86_64.AppImage
```

No installation is needed. The version is at the top left in the title bar, for
example `0.6.12`.

---

## 4. The first start after a new installation

At the first start there are no settings yet. The program sets everything up
itself. This happens in order:

### 4.1 The data folder is created

The program creates the data folder `~/.config/cambene`. In it, it creates five
subfolders:

| Folder | Contents |
|---|---|
| `tools` | tool and holder libraries from Fusion 360 |
| `fixtures` | models of table, chuck and jaws (STEP) |
| `lang` | your own texts and further languages |
| `posts` | the post processors, one file per control |
| `standard` | the tool table for a new installation |

The status bar at the bottom then says: "Folders for the app data made in …".

### 4.2 The program offers the app data for download

The folders are empty at first. The program compares them with a list of the
files that belong there. Then it opens the window **"Tools, fixtures and
languages"**. It shows which files are missing and how large they are together.

- **Download** fetches the files from GitHub. Every file is checked against its
  checksum. A file with a wrong checksum is not used.
- **Not now** closes the window. At the next start the program asks again. You
  can also open it again at any time with **Help → Load app data…**.

Download the files. Without them important parts are missing:

- Without `posts/linuxcnc.js` there is no NC program. The export is blocked.
- Without the models in `fixtures`, table and chuck are missing.
- Without `standard/cam_tools.json` you only have a small built-in tool table.

Later the program checks at every start whether files are missing. With the
update search switched on it compares with GitHub and also finds newer
versions. Otherwise it compares with its own list.

**Help → Load app data…** makes the same comparison at once and always with
GitHub, even if the update search is off. If something is missing or there is
something newer, the same window appears. Otherwise the status bar says "all
files are up to date". If GitHub cannot be reached, the status bar says so.

The program never replaces a file you have changed yourself.

### 4.3 The standard tool table is taken over

After the download the program takes over the standard tool table. The status bar
says: "Standard tool table loaded: 35 tools, 6 holders".

Among others it contains:

- end mills from Ø2 to Ø12
- ball mills from Ø2 to Ø8
- 90° chamfer mills from Ø4 to Ø10
- drills and twist drills for the tap holes M3 to M12
- a centre drill Ø3

The default holder is "Spindel ER20 (Spannmutter)", that is the ER20 spindle with
its collet nut. Tools and holders in the supplied table have German names.

Engraving points have a section of their own in the tool table, **Engraving
points**. You create a new one there with **+ New**. Chamfer mills with only one
cutting edge are shown there by the program itself; with the **Type** in the
editor you change this. For the calculation both are the same: a cone with a
tip.

On a relief and on free-form faces of a STEP part you can also choose engraving
points and tapered mills for the 3D rest finishing: they then go only where the
ball mill before them left material, with their real cone shape. When you change
the tool, the program sets the stepover to match the tip, for example 0.11 mm
for 20° and a 0.1 mm tip. Such fine rows take a long time. For finishing, the
auto plan still uses ball mills only.

How to finish a relief step by step is in
[section 9](#9-example-3-a-relief).

The standard table is taken over only as long as your table is still the built-in
one. A table you have changed always stays as it is.

### 4.4 The default settings

After a new installation these apply:

| Setting | Value | Where to change it |
|---|---|---|
| Process | Milling | card to the left of the tabs |
| Control | LinuxCNC | Setup → Machine and axes → Control |
| Tool change | by hand: stop with `M0` and a message | Setup → Machine and axes → Tool change |
| Arcs `G2`/`G3` | off | Setup → Machine and axes |
| Drilling cycles `G81`/`G83` | off | Setup → Machine and axes |
| Material | aluminium EN AW-6061 / 6082 (AlMgSi1) | title bar or stock window |
| Work envelope | not entered | Setup → Work envelope (soft limits) |
| Rotary axis | present but not set up | Setup → Machine and axes |
| Update search | off | Setup → Updates |

Without your order the program makes no contact with the outside. The exceptions
are the download of the app data, if you confirm it, and **Help → Load app
data…**.

### 4.5 The table appears

Finally the program puts the machine table into the view. The status bar says
"Table loaded". The table stands with its front left corner and its underside at
the machine zero point (X0 Y0 Z0).

The program saves all settings in `~/.config/cambene`. At the next start they are
there again. It saves the window layout, the display and the tiles when it is
closed.

---

## 5. The program window

### 5.1 The areas

- **Title bar** at the very top:
  - the menu **Project** and the button **Setup**
  - buttons to open, save, undo and redo
  - the name of the loaded file
  - the material. A click on it opens the list of materials.
- **Process card** on the left below the title bar: it shows **Milling**,
  **Plasma** or **Laser**. A click changes the process.
- **Tabs** beside it: PREPARE, SHAPES, PLAN, CHECK, SIMULATION, EXPORT and VIEW.
  Each tab has its tiles. Within their group you can move them with the mouse
  button held down; Esc cancels. The order is saved. You can reset it in the
  menu of the group (click on the group name, for groups with more than two
  commands).
- **Browser** on the left: it shows the part with its features, the table, the
  stock, the chuck and later the operations. Beside the tab "Model" every setup
  has its own tab: "Setup 1", "Setup 2" and so on. A setup is one clamping of
  the part, with its own position, its own stock, its own plan and its own NC
  program. The tab shows the plan of this setup with the run times. The chosen
  tab is highlighted, as in a web browser. A click on another tab continues work
  on that setup. The **+** behind the last tab creates the next setup: the
  milled part becomes the new stock. This works as soon as all toolpaths of the
  setup are calculated.
  The **×** on the last tab deletes this setup after asking. Earlier setups can
  be deleted only when the later ones are gone: their stock is what the earlier
  one leaves.
- **View** in the middle: the model in 3D.
- **Status bar** at the bottom: here the program reports what it has done.

### 5.2 The mouse in the view

| Input | Effect |
|---|---|
| drag with the right button | turn the view |
| right click on a part | menu of the part, the same as in the browser: auto plan, role, remove; if there is no stock yet, also **Create stock…** |
| drag with the middle button | move the view |
| mouse wheel | zoom towards the mouse pointer |
| click on a face | choose face or feature |
| Ctrl or Shift while clicking | extend the selection |
| click on a drawing laid on the part | mark the drawing: it gets a frame with handles at corners and sides; another click chooses what lies below it |
| drag with the left button on a drawing laid on the part | move the drawing, also round a tube; Esc cancels |
| drag a corner of the frame with the left button | make the drawing larger or smaller, in proportion |
| drag the middle of a frame side with the left button | stretch or compress the drawing in this direction only |
| drag the part with the left button | move the part on the table; if several parts are there, only the one you grabbed |
| Shift and drag the part with the left button | move all parts together |
| drag beside the part with the left button | draw a frame and mark features |

If a drawing laid on flat reaches beyond the part, it ends at the edge of the
part: only what lies on the part is engraved. This also applies at through
holes. The drawing keeps its size. If you move it, what was cut off appears
again.

Wound round a tube, a drawing goes round once at most. If its start and end come
close together while you drag the frame, they snap together exactly.

### 5.3 Useful keys

| Key | Effect |
|---|---|
| S or Ctrl+K | command search: find any command by its name |
| Ctrl+Z / Ctrl+Y | undo / redo |
| Space | play or pause the simulation |
| Home / End | to the beginning / to the end of the toolpath |
| ← / → | a bit back / forward |

Every button and every field explains itself when you rest the mouse on it.

---

## 6. Set up once: machine and tools

You make these settings only once. They then apply to all parts. Only the most
important ones are here. [Section 1](#1-the-setup-every-setting-explained)
explains all settings.

### 6.1 The machine

Click **Setup** at the top and choose **Machine and axes** on the left.

1. **Control:** choose your control. Supplied are LinuxCNC, Fanuc, Haas,
   Heidenhain, Grbl 1.1, grblHAL, FluidNC, Mach3, Mach4 and UCCNC. Below the
   choice it says what the control can do.
2. **Tool change:**
   - "Manual: stop, clamp the tool, touch off Z": the program stops with `M0`. A
     message says which tool to clamp.
   - "M6 tool change": the program writes `T… M6` and `G43 H…`. The lengths come
     from the tool table of the control.
   - If you have a fixed tool length sensor, it can measure at every change, see
     [6.3](#63-measuring-the-tool-length-on-the-sensor).
3. **Arcs:** switch them on if your control can do `G2`/`G3`. The program then
   becomes much shorter.
4. **Drilling cycles:** switch them on if your control can do `G81`/`G83`.
5. **Spindle:** enter power and torque. The program then calculates the stepdown
   from the power.

Then choose **Work envelope (soft limits)** on the left. Enter the travels of
your machine. Without them the program does not check whether the toolpaths fit
into the work envelope. A note then stands in the NC program.

### 6.2 The tools

In the PREPARE tab click **Table…**. There are two trees on the left:

- **Standard** contains the supplied and the imported tools.
- **Own** contains your tools. The program plans only with them.

In both trees the numbers begin at T1. Only the numbers of your own tools go into
the NC program.

Both are sorted first by the material the tool is meant for, then by kind. Tools
for several materials are under **All materials**. With **For material** you sort
a tool differently.

Several tools at once:

- **Ctrl** + click adds single ones, **Shift** + click all in between.
- A right click on a folder applies to all tools in it.
- Copying, deleting and the tick **Available** apply to all selected ones.
- The search field above the trees takes several words, e.g. "wood 6".

The line between list and properties can be moved with the mouse. A double click
on it restores the original width.

This is how you create your tools:

1. Select your tools under **Standard** and click **Copy to own**. With **Add**
   you create an entirely new one.
2. Check diameter, flute length and stickout from the holder.
3. Enter your T number. It stands like this in the NC program. Numbers of tools
   used in the plan cannot be changed.
4. Click **Save**. The table is in `~/.config/cambene/cam_tools.json`.

If you click another tool after a change, the change is kept. It goes into the
file with **Save**.

The tick in front of a tool of your own is called **Available**. The auto plan
takes only own tools with this tick. If a suitable one is missing, it says so. As
long as **Own** is empty, the program plans with the standard tools. If you then
create your first own one, the tools of the existing plan are added with their
numbers.

The auto plan looks at the **material** of the stock. It searches in this order
and takes the next group only if none in the one before fits:

1. Tools for this material. If "alu" is in the name, it counts as an aluminium
   tool, whatever else is in the name. It is the same for wood, copper, steel and
   the others. What you set with **For material** comes first.
2. Tools under **All materials**.
3. Tools for another material. The status bar then says how many operations are
   affected, and there is a note in the window of the operation.

Material comes before size: an aluminium cutter Ø 6 mm comes before a cutter
Ø 12 mm for all materials. For holes the diameter counts first, for engraving the
shape. For chamfers the program always takes a chamfer mill first. An engraving point only
gets its turn when no chamfer mill fits.

If you choose a machining method yourself, the program first takes an own tool
that is available, otherwise another own one. In the window of the operation you
can choose any own tool. If you choose one from **Standard** there through the
table, the program copies it to **Own**.

If, when a project is loaded, a T number stands for another tool in your table,
the status bar says so.

With the import you take tools from a Fusion 360 library. The dialog opens the
folder `tools` of the data folder.

**Centre drills**

The diameter is that of the thin pilot, e.g. 3.15. The program takes pilot length
and shank Ø from the usual sizes of DIN 333 as long as you enter none of your
own. Measure your tool. For a pointed spotting drill without a pilot, tick **No
pilot**.

**Own materials**

If your material is missing, create it yourself. The button **Own…** is in the
stock window, in the title bar at the material and in the tool table beside **For
material**.

In the tool table it also works with a right click on **Own** or a folder in it:
**New work material…**. It then stands there as a folder right away.

1. Under **Similar to**, choose the material that comes closest to yours. The
   starting values and the notes come from it.
2. Enter a name, e.g. "Birch plywood".
3. Adjust the cutting values and click **Save**.

The material is then at the top of the list and gets a folder of its own in the
tool table as soon as a tool is meant for it. If you change its values, the
operations of the part are calculated again. It is included in a saved project
file.

### 6.3 Measuring the tool length on the sensor

This section is for machines with LinuxCNC and a tool length sensor mounted in a
fixed place. Measuring is optional and off as supplied. Without a sensor you touch
off Z yourself for every tool.

With the sensor you touch off Z on the part only **once**. The NC program measures
all further tools itself after they are clamped. You do not need a macro in the
control for this.

**Set up once**

1. Connect the sensor to the probe input of the control. Press it by hand and
   check whether LinuxCNC shows the signal.
2. Home the machine. Move the spindle over the middle of the sensor and read X and
   Y in machine coordinates (`G53`).
3. Open **Setup → Machine and axes**. Leave the tool change on "Manual" and tick
   "Measure the tool length on the sensor".
4. Enter the values:

| Field | Meaning |
|---|---|
| Position (machine) | middle of the sensor, X and Y in machine coordinates |
| Down in rapid | how far it goes down fast above the sensor before it measures slowly. 0 measures from the very top. Even the longest tool must not reach the sensor in this move. |
| Probing distance at most | if the sensor has not triggered by then, the control stops with an error |
| Probing feed | first fast and second exact touch |
| Reference height Z | machine Z at which the spindle without a tool would trigger the sensor. The control then shows the real tool length. 0 works too. |
| Beside it from diameter | for face mills whose centre does not cut: from this diameter on, the tool stands beside the sensor and touches it with one edge. 0 means: all in the middle. |

Finally click **Save measuring program…**. This short program measures only the
tool that is clamped. You need it for every new part. If you have changed values of
the sensor, save it again and export the NC programs again too.

**For every new part**

1. Home the machine, clamp the part, touch off X and Y.
2. Clamp a tool that measures in the middle and start the measuring program.
3. Check whether the control now shows a tool length. If it says 0, do not touch
   off Z yet.
4. Touch off Z on the part with this tool and set it to zero.
5. Start the NC program.

**At every tool change**

1. The program moves up and stops with `M0`. The message names the tool.
2. You clamp it. With a wide tool you turn one edge in the direction given in the
   message.
3. You press **Resume**. The machine measures and goes on milling. **You do not
   touch off Z any more.** Otherwise the zero point is wrong for the other tools.

The first tool in the NC program is measured too.

**Caution**

- The way to the sensor crosses the table at retract height. Nothing may be in the
  way up there, not even for the longest tool. CAMbene does not check this way.
- CAMbene checks whether the sensor is inside the work envelope. This works only if
  work envelope and machine zero are entered.
- After a tool has broken, start the measuring program first.
- Make the first run without a part, with a low rapid override and your hand on the
  emergency stop. During the first measurement, press the sensor once by hand: the
  machine must stop at once and move back a little. After that the control reports
  an error because the second touch is missing. That is as it should be.

### 6.4 Measuring with M6 and your own measuring macro

You need this section only if the control itself is to measure on `M6`, for example
with an automatic changer. For changing by hand,
[6.3](#63-measuring-the-tool-length-on-the-sensor) is simpler.

CAMbene only writes the change here, for example `T5 M6`. A macro in the control
does the measuring. Only the control knows where the sensor is and how it is
connected.

**How a change runs**

1. The NC program calls `T5 M6`.
2. The control starts your macro for it. It moves up and has the tool changed.
3. The macro moves over the sensor and measures with `G38.2`.
4. It stores the length or sets it at once.
5. The NC program goes on. If **Tool length** is ticked, `G43 H5` follows first.

**Setting it in CAMbene**

Under **Setup → Machine and axes** choose "M6 tool change". The tick "Write G43 H…
after M6" must match your macro:

| What the macro does with the length | Tick |
|---|---|
| it writes it to the tool table (LinuxCNC: `G10 L1`) | on |
| it only sets it directly (LinuxCNC: `G43.1`), the table stays old | off |

**Caution:** if the tick is on in the second case, `G43 H…` overwrites the measured
length with the old value from the table. The tool can then run into the part or the
table.

If your macro starts with an M code of its own, enter it under **Command**. Then for
example `T5 M106` stands in the program.

**Setting it up in LinuxCNC**

Put the macro on M6. This takes one line in the INI file of the machine, in the
section `[RS274NGC]`:

```ini
REMAP=M6 modalgroup=6 ngc=change_measure
```

`change_measure` is the name of your macro file `change_measure.ngc` here. It is in a
folder listed under `SUBROUTINE_PATH`. An `M6` inside the macro itself is the normal
change of the control.

The macro must observe this:

- Before every sideways move it moves up, in machine coordinates (`G53`).
- It aborts if the sensor does not trigger.
- At the end it restores `G90` and the unit. Otherwise the NC program goes on
  wrongly.
- Every tool has the same T number in the tool table of the control and in CAMbene.

Probe Basic comes with a measuring routine: `tool_touch_off.ngc`. It writes the
length to the tool table with `G10 L1`, so the tick stays on. You set the sensor and
the measuring values in Probe Basic. An ordinary `M6` does not measure by itself
there. For that you need a macro that calls the measuring routine after the change.

**Zero point in Z**

Touch off Z on the part only when the tool is measured and its length is active.
After that this zero point applies to all measured tools. If you worked with "Manual"
before, touch off Z again.

**First test**

Write a short program with two tools. Set the zero point in Z far above the table and
run it without a part, with a low rapid override and your hand on the emergency stop.
After every change, check whether the tool length shown is right.

**Other controls:** CAMbene does not output `M6` for Grbl 1.1 and FluidNC. There only
the change by hand with touching off is possible. With grblHAL `M6` works, but the
tick must be off.

---

## 7. Example 1: a rectangular part

The file `testdata/feature_gallery.step` is a plate of 220 × 140 × 25 mm. It has
pockets, slots, holes, counterbores, a boss and a slanted face.

### Step 1: Open the file

1. Click **Project → Open STEP / DXF…**.
2. Choose `feature_gallery.step`.

The import runs in the background. The program puts the part in the middle of the
table, with its underside on the table surface.

Then it recognizes the features. In the browser it says "Features (24)" below the
part. Among others it finds:

- 4 holes: Ø10 through, Ø8 as a blind hole, twice Ø6 below a counterbore
- 2 slots: 53 × 8 × 6 mm and 40 × 10 × 6 mm
- 2 counterbores: Ø12 × 4 mm and Ø14 × 3 mm
- 5 pockets, one of them a round pocket Ø32 × 6 mm
- 1 boss Ø16 × 10 mm
- the outer contour 140 × 220 mm
- 8 flat faces

Click a feature in the browser. The view shows it in colour. With the tick in front of
it you exclude it from planning.

**Deleting a feature:** right click it in the browser under "Model" and choose
**Delete feature**. Its operations and their toolpaths go with it, the model stays the
same. If several features are marked (Ctrl or Shift while clicking), it applies to all
of them. Ctrl+Z brings everything back.

**Clicking edges:** with a click on an edge in the view you select the whole chain of
edges. If it does not belong to a feature yet, it first stands in the browser at the
top under **Selection**. There you decide:

- **Take over** makes a feature of it. The auto plan then plans it too.
- **✕** drops it. Ctrl+Z brings it back.
- If you give it an operation right away, for example with the **Contour** tile, it
  joins the features by itself.

The auto plan leaves out what stands under **Selection**.

**Several bodies in the file:** the program then does not know what is the part and
what is the vice, for example. Every body is in the part tree with "⚠ No role". Right
click the body and choose the role (on the assembly it applies to all, and likewise to
several marked bodies):

| Role | Meaning |
|---|---|
| Finished part | The part being made. No tool may cut into it. |
| Stock | Raw material, may be cut away. The stock you create must contain the whole body. |
| Fixture | Neither tool nor holder may touch it. It is not machined. |
| Reference geometry | Neither obstacle nor material. Only for bodies that are not there on the machine. |
| No role | Protected like the finished part. There is no NC program. |

A file with only one body is the finished part at once. Changing a role deletes the
toolpaths, because they were checked against the old roles. The project saves the
roles.

**Bodies that touch:** the program recognizes the features body by body. If a part is
split into two bodies that lie against each other, such as a frame and a base plate
that sits exactly in its opening, it plans each for itself: the toolpaths of the plate
then run round the outside of the plate, that is through the wall of the frame. The
program rejects such toolpaths and writes "Toolpath runs into the body "…", which lies
against "…"". Join the bodies in CAD (usually "Combine" or "Unite") and load the file
again. A body counts as touching if one of its corners lies on the surface of the other
(within 0.01 mm) or inside it.

**Milling several different parts at once:** this way they lie side by side on the
table and get one common program.

1. Load the first part with **Project → Open STEP / DXF…**.
2. Click **Project → Add file…** and choose one or more STEP files. The parts go to free
   places beside the first one. The same file once more gives a second piece.
3. Create stock, zero point and plan as usual. If they existed already, the program asks
   before adding and removes them.

The program saves all parts together as a STEP file beside the first part, for example
`halter_anordnung1.step`. The next time you add something it updates this file. If you
have saved the project or restarted the program, it creates a new one.

**Each part from a block of its own:** if single blocks lie on the table instead of one
plate, set this in the stock window (step 2).

1. At "Parts" choose **One block per part**. Every part gets a block with the allowance
   you have set. The sizes of all blocks are at the bottom of the window. If two blocks
   overlap, the program says so. Then open **Arrange**, switch on **A raw block for each
   part** and click **Arrange automatically**: the parts then lie so that every block has
   room.
2. Leave **Own zero point per block** switched on if you touch off each block separately.
   The first block then has G54, the second G55 and so on. If you click a point of a block
   in the **PREPARE** tab, only this block gets its zero point there, the others keep
   theirs. With **Shift+click** and with the buttons for the zero point it applies at the
   same place of every block. The browser and the beginning of the NC program say which
   zero point belongs to which part.
   Without the tick all parts count from one common zero point. Separate zero points are
   possible for nine blocks at most (G54 to G59.3), the RS274NGC standard does not allow
   more. Except on LinuxCNC it is six.
3. The jaws go to every block, left and right. If the neighbour is in the way there, they
   go to the front and the back. If there is no room there either, the program says how
   much distance is needed.

Set up the blocks on the machine as they stand in the view, or further apart, never
closer: the collision check uses the distance drawn.

**Removing a part again:** right click the part in the view or in the browser under
"Model" and choose **Remove this part…**. The others stay where they are; create stock and
plan again afterwards. **Delete all parts…** removes the whole model.

**Moving a part:** drag it to its new place in the view with the left mouse button. The
others stay where they are; bodies from the same file move together. If the part turns red,
it is too close to another one or not on the table, and it jumps back when you let go. If
there is stock or a plan already, the program asks first, because both must then be created
again. With the Shift key held down you move all parts together; stock and plan are kept.

**Arranging parts exactly, turning them or setting more pieces:**

1. Choose the **PREPARE** tab and click **Arrange** in the group "Placement".
   The parts on the table are already in the window.
2. With **Add parts…** you add further STEP files. In the list you set under "Count" how
   many times each part is milled. **Duplicate** adds another piece there.
   To remove parts, mark them: in the top view with a click, more with **Ctrl+click** or by
   drawing a frame, all pieces of a part with a click on its name. **Remove** and
   **Duplicate** below the top view and in the right-click menu apply only to the marked
   parts. If you drag one of them, all marked ones move.
3. Set the **Minimum distance**. It must be larger than the cutter that is to pass between
   the parts.
4. Drag the parts to their places in the top view. You turn a part with the dot above it.
   **Arrange automatically** puts them all close together. Red means: too close to another
   part or not on the area.
5. Click **Load arrangement**. An existing plan is removed.

Then it goes on as with a single part: stock, zero point, auto plan. They all apply to all
parts together. Every part stands as it does in its file. If one is to lie on another side,
turn it in CAD first. If you want another arrangement later, open the window again; the plan
is then calculated anew.

### Step 2: Create the stock

1. Choose the **PREPARE** tab.
2. Click **Model** in the group "Stock". The window "Create stock" opens.
3. Choose:
   - **Shape:** Rectangular
   - **Size:** From part + allowance
   - **Allowance:** 2 mm on all sides and at the top, 0 mm at the bottom
4. Choose the **Material**, for example aluminium EN AW-6061 / 6082. The program
   calculates speed, feed and stepdown from the material.
5. The result is at the bottom: 224 × 144 × 27 mm.
6. Click **Create**.

The stock appears as an outline round the part.

**Changing it later:** double click the stock in the browser in the **Model** tab, or right
click it and choose **Edit stock…**. The window opens with the present values. After
**Apply** you generate the toolpaths again. Stock left over from an earlier setup cannot be
changed this way.

Tip: you can also change the material later in the title bar. A click on the material opens
the list. All operations then get new cutting data.

### Step 3: Set the zero point

The zero point (WCS) is the point you touch off on the machine.

In the group "WCS" click:

- **Stock min:** the front left lower corner of the stock, or
- **Stock ctr:** the middle of the stock.

The view shows the "WCS" axes at this place. All coordinates in the NC program refer to this
point.

### Step 4: Fixtures (optional)

In the group "Machine" there are:

- **Jaws:** put two jaws against the stock
- **Spoilboard:** put a spoilboard under the stock
- **Fixtures:** remove the fixtures again

Later the program checks that no tool and no holder hits the fixtures. Holes and contours go
through the whole part. With a spoilboard the toolpaths may go into it a little.

### Step 5: Auto plan

1. Choose the **PLAN** tab.
2. Click **Auto plan**.

The plan runs in the background. A card shows the progress. After that the status bar says,
for example:

> Plan: 18 operations · 2 excluded · 18 with tool · 1 new setups · 24 features · 35 tools ·
> slanted face(s) Face F12 as step milling (the machine cannot tilt)

The 18 operations are in the browser in the order in which they run:

| No. | Operation | Tool |
|---|---|---|
| 1 | step milling of the slanted face F12 | end mill Ø12 |
| 2 | facing of the face F5 | end mill Ø12 |
| 3 | slot milling of the first slot | end mill Ø7 |
| 4–5 | pocket milling of the two counterbores | end mill Ø8 |
| 6 | slot milling of the second slot | end mill Ø8 |
| 7 | pocket milling of the pocket 50 × 40 × 10 mm with an island | end mill Ø8 |
| 8–11 | pocket milling of the other pockets and the round pocket | end mill D12 carbide |
| 12 | 3D finishing of the slanted face F12 | ball mill Ø6 |
| 13 | helical boring of the hole Ø10 | end mill Ø7 |
| 14 | drilling Ø8 | drill Ø8 |
| 15 | flattening the bottom of the blind hole Ø8 | end mill Ø6 |
| 16–17 | drilling the two holes Ø6 | drill Ø6 |
| 18 | contour milling of the outer contour | end mill Ø12 |

**Short ways:** operations with the same tool run one after the other. Among them the nearest
one always comes next, so that the head does not travel to and fro. This causes no additional
tool changes. It applies to pockets, slots, contours, holes, threads, engravings, chamfers and
wrapped lettering. If an operation contains several letters, the program also sorts these for
V-carving and wrapping. When wrapping, each letter is finished before the next one comes.
Clearing, facing, 3D machining and turn milling keep their place. If two features lie one above
the other, for example a pocket in a pocket, their order stays. The program does not change an
order you have set by hand.

Three things stand out:

- There is no drill Ø10 for the hole Ø10. The drill Ø10.2 is too large. That is why the plan
  mills the hole out with an end mill as a helix.
- The blind hole Ø8 is to have a flat bottom. After drilling, an end mill flattens the cone
  left by the drill.
- The face F12 is slanted. The machine cannot tilt. That is why the plan mills it in
  horizontal steps. Small stairs stay between the steps. A ball mill then smooths them (3D
  finishing). It mills only on this face.

**Changing an operation:** double click the operation in the browser. The operation window
opens. There you change the tool, the feed, the stepdown or the allowance, for example. Then
click **OK**: this takes over the changes and closes the window. **Apply** takes them over too
but leaves the window open.

**Several parts on the table:** the auto plan plans all of them together.

- **Planning only one part:** right click the part in the view or in the browser under "Model"
  and choose **Auto plan for this part only**. The operations of the other parts stay.
  Toolpaths milled after it are outdated: click **Toolpaths** once more.
- **Order:** above the list of operations you choose "by tool" or "part by part". By tool, the
  same jobs of all parts run one after the other, which saves tool changes. With "part by part"
  one part is completely finished before the next begins. Then clamp so that a part already cut
  free is still held.

**Planning yourself instead of the auto plan:** mark features in the view or in the browser. Then
click a strategy, for example **Pocket**, **Drill** or **Contour**.

**Reworking corners:** a large cutter clears a pocket quickly but leaves material in the inner
corners. A smaller cutter takes it afterwards:

1. Plan the pocket or contour, for example with the **Pocket** tile.
2. Leave the feature marked and click **Corners** under PLAN → 2D milling.
3. Click **Toolpaths**.

The new operation runs after the pocket or contour and goes only into the corners the large cutter
did not reach. The program chooses the smaller cutter from the tool table, you can change it in the
operation. A sharp inner corner always keeps the radius of the smaller cutter. At a holding tab the
corner is left standing. If nothing is left in the corners, the program says so and creates no
toolpath. If you change the large cutter, calculate the toolpaths again.

**Corners in the auto plan:** the auto plan creates the rework itself if a suitable smaller cutter is
at hand (under **Own** with the tick **Available**):

- If a large cutter clears the pocket and a smaller one finishes the wall, the smaller one first
  takes only the corners. Then it runs once along the whole wall. A cutter below Ø 4 mm makes two or
  more passes there.
- If the last cutter of a pocket or contour leaves material in the inner corners, **Rework corners**
  with a smaller one is added at the end.
- If hardly anything is left in the corners, it leaves this out. The same applies if the check
  refuses the toolpath; the reason then stands at the operation before it.

If you do not want the corners, delete the operation and calculate the toolpaths again. After an outer
contour the part must still be held firmly for the corners. Set **Tabs** in the contour for this if it
would come loose otherwise.

Stock clearing and step milling of a selected face stay with this face. The allowance on the
neighbouring sides and on the top beside it is left standing, except for a strip of about one cutter
radius. The operations of the neighbouring faces remove the rest, such as facing or the contour.

**Stock clearing with a finishing pass:** double click the operation and switch on **With a finishing
pass** under "Finishing in the last pass". Clearing then leaves an allowance that the last passes take
off. The default is one pass of 0.3 mm each on the floor and on the wall (on the floor at most the
stepdown). You can change the number and the mm per pass. The line for the wall appears only if there is
a wall or an island beside or on the face.

What is left after stock clearing:

| | Without a finishing pass | With a finishing pass (floor and wall) |
|---|---|---|
| Floor | nothing, it is milled to size | nothing, the last pass mills to size |
| Wall or island | 0.75 mm, a fixed safety distance | about 0.05 mm |

If the wall is to be finished without a finishing pass, mill it with an operation of its own, for
example with **Contour**.

### Step 6: Calculate the toolpaths

Click **Toolpaths** in the PLAN tab (the first tile). The calculation runs in the background. After that
the status bar says:

> Toolpaths generated: 18/18 · 4 × engagement larger than planned

The toolpaths appear in colour in the view. The note "engagement larger than planned" is a warning. In
some places the cutter takes more material than planned, for example in a corner.

If a toolpath cannot be made safely, it is missing. The status bar then gives the reason.

### Step 7: Check

1. Choose the **CHECK** tab.
2. Click **Check** (feasibility). The status bar says:

   > Feasibility: 17 ok · 1 limited · 0 impossible

3. Click **Findings**. The window shows what is limited and why. Here it is the pocket 50 × 40 mm with
   its island. With **Clear** at the top of the window you remove all findings. The window closes. New
   findings appear at the next planning or checking.
4. Choose an operation and click **Collision**. The program checks cutting edges, shank, holder and
   spindle against table, fixtures, stock and part. With **Next** you jump to the next hit.

### Step 8: Simulation

1. Choose the **SIMULATION** tab.
2. Click **Play** or press the space bar.

The tool runs along the path and removes material. With the tiles you jump:

- **Start** / **End**: to the beginning or end of the path
- **◀T** / **T▶**: to the previous or next tool change
- **◀Op** / **Op▶**: to the previous or next operation

Look especially at the places where the tool plunges into the material.

### Step 9: Write the NC program

1. Choose the **EXPORT** tab.
2. Click **Program** (export the NC program, all operations).
3. Choose folder and file name. For LinuxCNC the program suggests the ending `.ngc`.

> **Important for LinuxCNC and Probe Basic:** the file must end in `.ngc`. Leave the suggested ending as
> it is. Probe Basic does not open a file ending in `.nc`. Other endings work only if they are entered in
> the INI file of your machine under `[FILTER]` as `PROGRAM_EXTENSION`. If you save with another ending,
> the program writes the file all the same and then shows a warning.

The program writes the file. Then it reads the file back in and compares it with the checked toolpaths.
The export is finished only if everything agrees. The status bar says:

> NC program exported: …/feature_gallery.ngc · Work envelope not entered (Setup) — not checked

The second part appears only as long as the work envelope is missing (see [6.1](#61-the-machine)).

For this part the program has about 55,000 lines. With the default setting "tool change by hand" there is
a stop with `M0` before every new tool. Here there are 9. How to read the program is in
[section 10](#10-reading-the-nc-program).

### Step 10: Clamp again (optional)

If the part also has something to mill on another side, clamp it again after the first clamping:

1. First calculate all toolpaths of the first clamping. An outdated toolpath blocks clamping again.
2. In the browser click the **+** behind the last setup tab. The tab "Setup 2" is created. At first the
   part lies as before.
3. Lay the part differently: click the face that is to be at the bottom, then **Face on table** in the
   **PREPARE** tab. To turn the part over, this is the top face. **±90°** turns the part on the table. The
   stock turns with it every time.

Each setup is a clamping of its own. A click on its tab in the browser continues work on it.

The milled part is now the stock of the new clamping. It lies on the table centre. The clamping begins
without a plan: click **Auto plan** and **Toolpaths** again.

This is how the new stock is made:

- **Outside** it is the model plus the allowance that is still standing. A side whose allowance the first
  clamping milled away lies exactly on the size of the part, e.g. the faced top. Where the allowance still
  stands, the side lies exactly on the size of the old stock, e.g. the underside.
- **Inside** the program takes from the simulation what is already milled. A through hole therefore stays
  open, and a pocket on the underside is still full.
- If the outer contour reaches only to the underside of the part, a rim as wide as the stock is left in
  the allowance below. After turning over it is at the top, and the second clamping mills it away.
- Size and allowance in the browser then refer to the box round the outermost material, such as this rim,
  not all round. The collision check uses the real shape: a tool above the milled part does not collide
  just because the rim stands higher further away.
- If you lay the part on a side in the new clamping, the program reads the stock in again in its new
  position. Edges are then accurate to about one grid cell, that is 0.2 to 0.5 mm.

Only what is still to be milled is planned:

- In every clamping after the first, the auto plan leaves out the features where the clampings before have
  left no stock.
- If a clamping before milled a feature and left a rest, such as in the corners of a pocket that the cutter
  radius does not reach, the auto plan plans a **rest operation**. It is called "Rest: …", takes a tool
  smaller than the smallest one used before, and its toolpath goes only where stock still stands. It plunges
  beside it, in the pocket that is already empty. Stock thicker than 0.5 mm counts as rest. If there is no
  smaller tool, the plan says "Rest left standing". If the smaller tool does not reach the rest, the
  operation says "the tool does not reach the rest".
- If nothing at all is left to do, the auto plan says "Nothing left to plan".
- Pockets and slots are recognized from above. A pocket that is open to the side in the present position
  therefore does not count as a pocket. Its wall facing up lies below the part and is not a floor. Such a
  wall is reported as a face "covered by the part above" and is not faced. The pocket is recognized in the
  clamping in which its opening faces up.
- The auto plan also leaves out the features the spindle cannot reach in this position, for example a hole
  that now points sideways. They count among the excluded features. You need another clamping for them.
- A toolpath the spindle cannot run does not count as milled in the stock taken over. The material stays for
  the next clamping.
- The program does not plan a hole again that a clamping before has already drilled to its full depth. The
  operation then says "finished already: …" with the name of the earlier operation.
- A toolpath that no longer touches anything of the stock taken over is not created. The operation then says
  "milled in the clamping before already".

Changing between clampings and exporting:

- The clampings are above the list of operations. A click changes between them. Each has its own position, its
  own stock, its own plan and its own NC program. The view always shows only the chosen clamping: its part,
  its stock and its toolpaths.
- Exported is always the clamping you are working on. The program suggests a file name of its own for it. The
  first line of the program names the clamping.
- The project saves all clampings.
- So far, clamping again works only with STEP files, only for milling and only for parts on the table, not on
  the rotary axis.

---

## 8. Example 2: a round part on the 4th axis

The file `testdata/stl/rundstab_berlin.stl` is a round bar with Ø50 mm and a length of 160 mm. On its mantle is
lettering with 144 characters, 1 mm deep. The mesh has 712,116 triangles.

The part is clamped in the jaw chuck of the rotary axis. The rotary axis turns while milling. The tool always stands
at right angles to the mantle.

### Step 1: Set up rotary axis and chuck (once)

1. Click **Setup** at the top and choose **Machine and axes**.
2. Under **Axes** choose "4 (X/Y/Z + rotary axis: positioned 3+1 and simultaneous)". After a new installation this is
   already chosen.
3. Under **Rotary axis** choose the axis of your machine, for example **A about X**. With this the program also
   switches on "NC program outputs the rotary axis".
4. Tick **Jaw chuck entered**. The program puts a chuck K11-100 at the edge of the table.
5. Check the sizes of the chuck:
   - **Axis height above table:** centre of the rotary axis above the table surface
   - **Position across the axis** and **Chuck face:** where the chuck stands
   - chuck Ø, chuck length and jaw length
   Measure these values on your machine.
6. Enter the **Clamped length**, for example 15 mm. This is how far the stock sits in the chuck.

You find the same in the PREPARE tab under the **Chuck** tile. A click on the arrow ▾ at the lower right opens the chuck menu, elsewhere the tile switches the chuck on and off. There you
can also choose another chuck model, for example K11-160 or one with four jaws.

The axis height must suit the stock that is clamped. The jaws open to the diameter of the stock. With a K11-100 and
stock of Ø50 they reach about 62 mm outwards from the axis. So the axis height must be greater, otherwise the jaws are in
the table.

### Step 2: Open the file

1. Click **Project → Open STEP / DXF…** and choose `rundstab_berlin.stl`.
2. By the ending `.stl` the program sees that it is a mesh and loads it without asking. An STL stores no unit. Its
   numbers count in the unit under **Setup → Language → Unit**. Here it must say **Millimetres**: the part then measures
   160 × 50 × 50 mm.
3. The mesh is very fine and has no holes or pockets. That is why the program loads it as a relief.

The program saves two files beside the STL: `rundstab_berlin_relief.step` and `rundstab_berlin_relief.stl`. Do not delete
them. A saved project needs them.

### Step 3: Clamp on the 4th axis

After loading, the program sees a long bar. It asks:

> **Shaft found** – the part looks like a shaft. Clamp it on the 4th axis?

Click **Clamp on 4th axis**.

- The part now lies on the rotary axis and sits in the chuck.
- The zero point G54 is on the axis centre at the free end face.
- In the browser there are now three features:
  - "Relief (712116 triangles)": the shape of the bar
  - "Lettering in the mesh unrolled: 144 characters, 1.00 deep on Ø50.0, V-flanks 102°": the lettering on the mantle
  - "All round Ø50.0 × 141.0": the area that is milled all round

If you chose "Leave on the table", clamp later in the PREPARE tab with **On 4th axis**.

### Step 4: Create round stock

1. Click **Model** in the PREPARE tab.
2. Choose:
   - **Shape:** Round. The axis of the stock follows the rotary axis.
   - **Size:** From part + allowance
   - **Allowance radius:** 2 mm
3. Click **Create**.

The stock now has Ø54 mm. The jaws of the chuck close on the stock.

Be sure to choose **Round**. With rectangular stock the program would mill off the corners of a box.

### Step 5: Auto plan

Click **Auto plan** in the PLAN tab. The plan creates two operations:

| No. | Operation | Tool |
|---|---|---|
| 1 | All-round 3D (roughing) | end mill Ø12 |
| 2 | Wrapped V-carving | chamfer mill D4 90° |

- **All-round 3D** mills the bar to its shape all round. The part turns. The cutter stands radially and runs along the
  shape in levels.
  If the stock is no thicker than the part (**Allowance radius** 0) and only the lettering lies below the mantle, the auto
  plan leaves out All-round 3D. The status bar says so. With the **All-round 3D** tile you can create it all the same.
- **Wrapped V-carving** mills the lettering. The tip of the chamfer mill stands radially. The depth follows the width of
  the letters.

If lettering has straight walls instead of V flanks, the auto plan plans **Wrapping** with end mills. Each letter gets the
largest end mill that fits through all its strokes. If none is narrow enough for all strokes, the plan takes the smallest
one that has a toolpath, and a note at the operation says that narrow places are left standing.

**Engraving only the centre line:** mark the lettering and click **Wrap E** (wrapped engraving) under PLAN → 4th axis. The
tool runs along the middle of each stroke once, it does not clear wide places.

- You set the depth in the operation. It is the same everywhere. Only where the stroke is narrower than the groove does a
  pointed tool stay shallower.
- If the stepdown set is smaller than the depth, the tool runs along the line several times.
- If a tool you chose yourself does not fit into the stroke, the program asks before calculating whether it is to create
  the toolpath all the same.
- First remove the excess all round (All-round 3D or Mantle clearing). Otherwise engraving only mills a groove into the raw
  material.
- The auto plan does not create this operation by itself for lettering in the model.

**Milling the end of a round tube:**

1. Clamp the tube under PREPARE with **On 4th axis**. The end you want to mill points away from the chuck.
2. Create the stock. For a round tube on the 4th axis **Round** is already chosen. Give it the diameter of the tube and make
   it longer than the part on the free side, for example by 30 mm. At **Wall** the thinnest wall into which the part fits is
   already entered. If your tube is thicker, enter its wall.
3. A slanted or shaped end is planned by the **auto plan** itself. For a straight end click PLAN → 4th axis → **Tube end**.
4. Read the notes at the operation. They say how much is left at the edge because the cutter always points to the centre of
   the tube.
5. The scrap falls off at the end. Support it. A thin wall vibrates and can tear; a plug in the tube helps.

With a wall of 0 the program treats the stock as a solid bar. In the simulation a core is then left inside that does not exist
in a tube.

The wall applies to all round stock. If an engraving round such a tube is deeper than the wall, a note at the operation says
so. For rapids the tube still counts as solid: the tool does not move through the bore in rapid.

**Windows and holes in the wall of a round tube:**

Clamp the tube as above and click **Auto plan**. Every window becomes a pocket toolpath: the 4th axis turns the tube until the
window is at the top, and stands still. Then the cutter clears the window straight through the wall. No scrap piece falls off.

- The corners keep the radius of the cutter. The radius is given as a note at the operation. If there is one, the auto plan
  takes a cutter at most a third as wide as the window.
- It also works by hand: click an edge of the window, outside or inside. The program marks the whole rim. **Pocket** clears the
  window. **Contour** only cuts it out along the inside of the rim. This is faster, but the piece cut out falls into the tube at
  the end. If it is to stay in place, set the **Tabs** in the operation on the page **Passes** and break it out afterwards.
- The wall is curved. So at every depth the cutter moves only where the wall is still standing.
- Holes are always made from outside and go all the way through the curved wall.
- If a window reaches too far round the tube or its edges do not match a straight cut, the program does not plan it and gives the
  reason.
- The program plans windows only in the first clamping.
- A thin wall vibrates. A plug in the tube helps here too.

**Winding a drawing round a tube or a shaft:**

1. Click **Template** under SHAPES and choose a DXF or SVG file. The part must already have stock.
2. The window shows the mantle unrolled, the top is in the middle. **Wind round the mantle** is ticked. Set width, position and
   depth and click **Apply**.
3. Clamp the part under PREPARE with **On 4th axis** if it is still on the table. The drawing goes with it.
4. Mark the drawing and choose **Engrave**, for areas also V-Carving.

**Writing and engraving a text** (on a plate or round a shaft):

1. Click **Text** under SHAPES. For engraving the part must already have stock.
2. Type the text, several lines if you like. Choose **Font** and style. You can choose from the fonts of your computer and a
   built-in one, but only those that have all characters of your text. Each name is shown in its own font. The top view shows at
   once how the text lies.
3. Set the **Letter height** (height of the capitals). If you change the width instead, the lettering grows with it. **Spacing**
   moves the letters apart or together.
4. Set position and depth and click **Apply**. Instead of engraving, you can also make a pocket, an opening or a cut-out.
5. Choose **V-Carving** or **Engrave** as for a drawing.

**Single-line fonts** are made for engraving: their letters consist of single lines, and the cutter runs along each stroke once.
In the font list "single line" stands beside them on the right; the tick **single-line fonts only** hides the others. Then choose
**Engrave**. For V-carving, pocket, opening and cut-out you need a normal font. Fonts with the note "digits only" have no letters.

**Fonts of your own** need not be installed in the system. Open the font list, click **Own fonts …** and copy the files to the
folder that opens (`~/.config/cambene/fonts`). TTF and OTF work, and single-line fonts as SVG fonts. They appear in the list
right away.

**Changing text or drawing later:** right click what you laid on in the browser in the **Model** tab and choose **Edit…**. The window
opens again; change text, font, size, position or depth and click **Apply**. The operations stay, you generate their toolpaths
again. For those from version 0.7.42 and older the text is not stored: there only size, position and depth can be changed. This
applies to engravings; pocket, opening and cut-out become part of the model.

The status bar also says:

> refused: All round Ø50.0 × 141.0: no ball mill for finishing whose flutes reach the deepest point

So the finishing with a ball mill is missing. The ball mills of the standard table are too short for it. For a finished part, add a
ball mill with longer flutes to the tool table and plan again.

### Step 6: Check the tool for the lettering

From the supplied table the auto plan takes the "Fasenfräser D4 90 Grad Z3 VHM", a 4 mm carbide chamfer mill with 90°. You can leave
it like that. Only check whether the **Tip Ø** in the tool table matches your cutter: if the real tip is wider than entered, the
letters become too wide.

If you want to use another tool:

1. Double click the operation **Wrapped V-carving** in the browser.
2. In the area **Tool** choose the cutter or engraving point. The more pointed the tool, the longer the toolpath.
3. Click **Use tool values** and then **OK**.

### Step 7: Calculate the toolpaths

Click **Toolpaths**. The status bar says:

> Toolpaths generated: 2/2

If a toolpath is missing, the reason is in the status bar. A frequent cause: the holder comes too close to the chuck. Then a shorter
clamped length helps (step 1). With a clamped length of 30 mm the lettering was blocked in this example, with 15 mm it worked.

### Step 8: Simulation

Choose the **SIMULATION** tab and click **Play**. The part turns in the view. You see how the end mill roughs the bar all round and the
chamfer mill mills the lettering.

The bar at the bottom shows X, Y and Z as they stand in the NC program: Z is the height of the tool on the machine, even when the
rotary axis is turned.

You can also turn the rotary axis by hand:

- A click on the chuck turns by +90°, Shift+click by −90°.
- Dragging the chuck turns in steps of 5°.
- A double click puts the axis back to 0°.

### Step 9: Write the NC program

Click **Program** in the EXPORT tab and save the file. In this example the program has about 134,000 lines.

It additionally contains:

- `G0 A…`: the rotary axis moves to a position.
- `G93`: feed in inverse time. The rotary axis turns while cutting. After that `G94` switches back to mm/min.
- a comment "Fixtures are assumed to rotate with the part [chuck/tailstock]"

If the output of the rotary axis is missing, the program blocks the export. It then says: "the postprocessor does not output the
rotary axis (Machine → rotary axis)". In that case tick "NC program outputs the rotary axis" under Setup → Machine and axes → Rotary
axis.

Not every control can mill in 4 axes simultaneously. LinuxCNC, Haas and UCCNC can. Fanuc, Grbl, grblHAL, FluidNC, Mach3 and Mach4
block such toolpaths with a reason.

---

## 9. Example 3: a relief

A relief is a shape on a plate, for example an animal's head or an ornament from an STL file. This example shows how to finish it, get
clean inner edges and make the surface smoother.

### Step 1: Open the file and create the stock

1. Open the STL file as in [example 1](#step-1-open-the-file). The program recognizes it as a relief.
2. Click **Model** in the PREPARE tab and create rectangular stock.

### Step 2: Auto plan

Click **Auto plan** in the PLAN tab. Depending on the relief it creates these operations:

| Operation | What it does |
|---|---|
| 3D roughing | clears the stock in levels |
| 3D rest roughing | clears with a smaller cutter where the large one did not reach |
| 3D finishing | runs over the whole relief in rows with a ball mill |
| 3D rest finishing | goes with a smaller ball mill only where material is still standing |
| Pencil finishing | runs once along the inner edges |

The two rest operations and **Pencil finishing** are added only if they are worthwhile. At **Pencil finishing** a note then says how
many millimetres of inner edges the program has found.

### Step 3: Calculate and look at the toolpaths

1. Click **Toolpaths**. With a fine relief this takes a moment.
2. Look at the surface in the **SIMULATION** tab.

### Step 4: Pencil finishing by hand (optional)

Pencil finishing follows inner edges where the cutter touches on two sides at once, for example at the foot of a wall or at the bottom
of a narrow groove. If the auto plan has not created **Pencil finishing**, it also works by hand:

1. Mark the relief.
2. Click **Pencil** under PLAN → 3D milling.
3. Click **Toolpaths**.

A smaller ball mill is preset. You can also choose an engraving point in the operation. The toolpath runs after the finishing and is much
shorter than fine rows over the whole surface. If you plan the 3D finishing anew with its tile, it stays. A new auto plan creates
everything anew.

If you want to follow the inner edges first with the ball mill and then with an engraving point:

1. Right click **Pencil finishing** in the browser and choose **Duplicate**. A second, identical operation now stands behind it, and its
   window is open.
2. On the page **Tool** choose the engraving point and click **OK**.
3. Right click the copy and choose **Generate toolpaths**. The program then calculates only this toolpath, the others stay untouched. Only
   with a freshly loaded project, or if something before it has changed, does it calculate the operations before it once as well.

**Duplicate** exists for every operation. The copy always runs after its original. If you click the **Pencil** tile once more, this
replaces only the operation with the suggested ball mill. Copies and pencil operations with another tool stay.

### Step 5: Change the direction of the rows (optional)

The quickest way is a level. The program then calculates the stepover from the material of the stock and the cutter:

1. Set the material of the stock.
2. Double click the operation **3D finishing** in the browser and open the page **Passes**.
3. Under **Surface** choose the level **Coarse**, **Good** or **Fine**. Move the mouse over a level to see its values.
4. Click **OK** and then **Toolpaths**.

On a relief the level also lays the rows so that they run up and down most of the slopes. If you change cutter or material later, the
stepover is calculated again. If you enter another stepover yourself, yours applies and the level is off. Rest finishing has its own
level. The levels exist only with ball and bull nose mills.

You can also set the rows by hand.

The rows of the 3D finishing run along X. On flanks that lie lengthwise to them the ridges get coarser. Then another direction helps:

1. Double click the operation **3D finishing** in the browser.
2. Open the page **Passes**.
3. Under **Rows** set the **Direction to X**, for example 45° or 90°.
4. If it is to be smoother, tick **Then once more across them**. A second pass then runs at right angles to the first. This makes the
   toolpath longer.
5. On a relief there is often a shorter way: tick **Even spacing on flanks too** instead. Rows are then added only where they are too far
   apart on the surface. This works only with a ball mill.
6. Click **OK** and then **Toolpaths**.
7. Compare the surface: by eye in the simulation or in figures with step 6.

The same works on free-form faces of a STEP part. There the finishing then runs in rows instead of Z levels.

### Step 6: Measure the surface (optional)

The program tells you in figures how much material still stands above the model after finishing. This way you compare two settings:

1. In the **SIMULATION** tab choose the last operation and play it to the end. The measurement is always taken at the place where the
   simulation stands.
2. Click **Measure** (surface) in the **CHECK** tab. A window shows:
   - what percentage of the surface has at most 0.05, 0.1, 0.2 and 0.5 mm too much
   - how much is left at most on 90 % of the surface
   - the largest rest and where it is
   - whether anything was milled too deep
3. Change something, for example the direction of the rows, and calculate the toolpaths again.
4. Play to the end again and click **Measure again**. The old values then stand beside it under "before".

It is measured at right angles to the surface. Walls steeper than 80° are left out, their size is given under "too steep, not measured".
The **Target/actual colours** in the view show where the material stands.

After that you check and write the NC program as in [example 1](#step-7-check).

---

## 10. Reading the NC program

A program for LinuxCNC begins like this (shortened):

```
(Part: feature_gallery.step  Date: 2026-12-22 22:41)
( CAMbene program: 18 operations, LinuxCNC )
(CAMbene section 1: Step milling )
G21 (mm)
G90 (absolute)
G17 (XY)
G64 P0.0100 Q0
(MSG, T11 …: clamped and Z touched off? Continue with Resume)
M0
G54
S5000
M3
...
```

The lines mean:

| Line | Meaning |
|---|---|
| `(Part: …)` | loaded file and date of the export |
| `(CAMbene section 1: …)` | beginning of an operation |
| `G21` | sizes in millimetres |
| `G90` | absolute coordinates |
| `G17` | working plane XY |
| `G64 P0.0100` | the control may deviate from the toolpath by 0.01 mm at most |
| `(MSG, …)` and `M0` | tool change by hand: the control stops and shows the message |
| `(CAMbene tool sensor: start)` to `(… end)` | the machine measures the tool on the length sensor (`G38.2`) and uses its length (`G43.1`) |
| `T11 M6` and `G43 H11` | tool change with M6: fetch tool 11 and use its length |
| `G54` | zero point G54 |
| `S5000` and `M3` | start the spindle clockwise with 5000 rpm |
| `G0` | rapid |
| `G1 … F…` | feed with F mm/min |
| `M5`, `M9` | spindle off, coolant off |
| `G53 G0 Z…` | retract in machine coordinates |
| `M2` | end of program |

Before the first command there are about 20 header lines with comments. The first `M0` or `T… M6` comes after them.

If an operation with the same tool follows directly on the previous one, there is no new change. Only the comment "Tool stays in the
spindle, as in the section before" stands there.

---

### Adjusting a size on the machine (G41/G42)

For a fit the calculated size is often not enough: the cutter is a little thinner than its nominal size or is pushed aside. With cutter
compensation you adjust the size on the machine without calculating again. This works with LinuxCNC, Fanuc and Haas, on outer contours
and for helical boring.

**LinuxCNC:** the value stands in the program.

1. Open the operation, go to the page with the passes and switch on **Cutter compensation (G41/G42)**. For a contour the program sets the
   approach to an arc.
2. Click **Toolpaths** and write the NC program. This operation now has the line `#<korrektur>=0.0000`.
3. Mill the part and measure it.
4. Enter half the deviation in this line and run the program once more.

| Measured | Enter |
|---|---|
| boss 0.04 mm too thick | `#<korrektur>=-0.0200` |
| boss 0.04 mm too thin (next part) | `#<korrektur>=0.0200` |
| hole 0.04 mm too tight | `#<korrektur>=-0.0200` |
| hole 0.04 mm too wide (next part) | `#<korrektur>=0.0200` |

Remember: plus leaves more material, minus takes more away. You can also enter the same value in the operation, then it is already in the
program at the next export. The toolpath stays valid.

**Fanuc and Haas:** the value stands in the offset table of the machine.

1. Switch on cutter compensation in the operation as above and leave **Correction per side** at 0.
2. Write the NC program. It contains for example `G41 D55`, and as a comment which D belongs to which tool (`T5: D55`).
3. On the machine, set geometry **and** wear of this D to 0 before the first run.
4. Mill the part, measure it and enter half the deviation as wear, with the same sign as in the table above. If your machine treats D as a
   diameter, enter twice the value.

> **Caution:** the cutter radius never belongs in this D. It is already in the toolpath and would be counted twice. Unlike LinuxCNC, the
> machine does not stop if the value is too large.

The D number is the tool number plus 50, so that you do not hit a value already in use. If your control does not have that many offset
numbers, change this under Setup → Machine in the settings of the control. If H and D share one table on your Fanuc, D must not be the
number of a tool length.

Good to know:

- More than 0.2 mm per side is not intended. On LinuxCNC the machine then stops with a message before it moves. On Fanuc and Haas you have
  to watch this yourself.
- The toolpath is checked and simulated with the value 0. So keep more than 0.2 mm distance from fixtures.
- On LinuxCNC every operation in the program has its own line, you enter the value for each one separately. On Fanuc and Haas one D applies
  to all operations with this tool.
- Try it in the air above the part first.

## 11. Saving the project and starting over

### Saving the project

Click **Project → Save CAM project…** or the disk symbol. The project (`.camproj`) contains plan, toolpaths, tools, stock, material and
view.

With **Project → Load CAM project…** you open it again. The program then reads the model file again. If it has changed, it asks and
transfers the plan to the new part, as described in the next section.

### The model was changed in CAD

Save the STEP file in CAD under the same name and click **Project → Reload model**. You do not have to create the plan again:

- The part stays in its position and at its place on the table.
- Every operation goes over to the matching feature of the new part, with tool and cutting data. This also applies if a hole is now
  larger, a pocket deeper or both are in another place. If an operation went down to the bottom, it goes down to the new bottom.
- Operations whose feature no longer exists are dropped.
- All toolpaths are dropped. Click **Toolpaths** afterwards.
- If the size of the part has changed, the program creates the stock anew with the same allowance.

After that a window shows what has changed, moved, gone and is new. Look at the changed features: the program keeps the tool even if the
hole now has another diameter. New features have no operation yet.

Good to know:

- Reloading cannot be undone. Save the project first if you are not sure.
- With several clampings only the first one stays. The stock of the later ones depends on the old part.
- Mantle clearing, profile turning, all-round 3D and tube end milling are dropped and created anew with their tile or the auto plan.
- A changed STL or DXF file is opened anew as before.

### Sending the part straight from CAD

If your CAD can send a part to another program, enter CAMbene there, as argument only the placeholder for the file and as format STEP. In
SolidCraft (from 0.75) this is on the insert tab, in the files group, with the command to send to an app and a new app; the placeholder is
`{file}`. Do not use the command to send to a slicer: that usually gives a mesh (STL or 3MF) instead of STEP.

- At the first sending CAMbene opens with the part.
- If you send the same part again after a change, the window that already has it open comes to the front and asks whether it is to reload the
  model. If a calculation is running there or a dialog is open, the question comes afterwards.
- If another file arrives, the open window asks what it is. **Load as changed state** transfers your operations to the new part. **Open in new
  window** leaves your open project as it is.

"The same part" means the same file in the same place. SolidCraft creates another file as soon as you send other bodies with it; usually
**Load as changed state** is then right. If several windows are open, the one with the same design asks, otherwise the one in which a part was
loaded last. The same question comes when you open a STEP file with CAMbene in the file manager.

SolidCraft deletes files it has sent from its own folder after seven days; a project then no longer finds its model. So put the file in a
fixed folder if you need the project for longer.

### Undo

Almost every step can be taken back with Ctrl+Z: operations, the auto plan, the stock, the zero point, the material and moving the part. Up to
50 steps can be taken back.

### Starting over

**Project → Start over** closes part, stock, operations and toolpaths. The program is then as it is after the start. Settings and the saved tool
table stay. The program asks first. A project you have not saved is lost.

---

## 12. When something does not work

| Message | What to do |
|---|---|
| "Post processor … not found" | The app data are missing. Choose **Help → Load app data…** and click **Download**. |
| "Export refused: … the postprocessor does not output the rotary axis" | Setup → Machine and axes → Rotary axis: switch on "NC program outputs the rotary axis". |
| "Export blocked: … holder collision" | The holder hits a fixture. Move the fixture, shorten the clamped length or choose a tool with a longer stickout. |
| "Part gouge: tool cuts … mm into the part" | Choose a smaller tool and calculate the toolpaths again. |
| "Toolpath runs into the body "…", which lies against "…"" | Two bodies of the file lie against each other and are planned separately. Join them to one body in CAD and load the file again, see [step 1](#step-1-open-the-file). |
| "no ball mill for finishing …" | Add a ball mill with longer flutes to the tool table and plan again. |
| "1 of 2 operations missing (no toolpath)" | An operation has no toolpath. The program is written all the same, without this operation. The header of the program names it. |
| "Work envelope not entered (Setup) — not checked" | Fill in Setup → Work envelope (soft limits). |
| LinuxCNC or Probe Basic does not show or open the file | The file must end in `.ngc`. Rename it or export again, see [step 9](#step-9-write-the-nc-program). |
| An operation is "outdated" | Something about stock, tool or machine has changed. Click **Toolpaths**. |

What the program cannot do in principle is in [LIMITATIONS.md](LIMITATIONS.md).

---

## 13. Where the files are

| What | Where |
|---|---|
| tool table, machine, materials | `~/.config/cambene/cam_tools.json` |
| window and display | `~/.config/cambene/app.ron` |
| app data | `~/.config/cambene/tools`, `fixtures`, `lang`, `posts`, `standard` |
| setups under a name of your own | `~/.config/cambene/setups/` |
| fonts of your own | `~/.config/cambene/fonts/` |
| cache | `~/.cache/cam-develop/` |
| models made from an STL | beside the STL file (`…_relief.step`, `…_relief.stl`) |

When saving, the program puts the previous tool table beside it as `cam_tools.json.bak`. If the table is ever unreadable, it makes a copy as
`cam_tools.json.unreadable` and starts with the built-in table.

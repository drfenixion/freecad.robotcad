# MCP Agent (Model Context Protocol)

RobotCAD provides an **MCP server** that lets an external LLM agent (Roo, Cline,
Continue, Claude Desktop, ...) control the RobotCAD document: download ready-made
parts from the step.parts catalogue, model the missing ones with FreeCAD Python
(`create_object` / `modify_object`), create robots, links, joints and collisions,
position and rotate objects, set materials, compute mass/inertia, measure geometry
and take 3D view snapshots. It is the only MCP server a robot build needs.

## Quick start

1. Open FreeCAD with the RobotCAD workbench loaded.
2. Toolbar → **MCP Agent** (robot-with-connector icon) → **Start server**.
   An HTTP MCP server starts on `http://127.0.0.1:8006/mcp`.
3. Copy the config (**Copy HTTP config** / **Copy stdio config**) into your
   agent's settings.

### VS Code (`.mcp.json`)

> Roo / Cline expect `mcpServers` as an **object** and the HTTP transport type
> `streamable-http` (not `http`, which is rejected).

```json
{
  "mcpServers": {
    "robotcad": {
      "type": "streamable-http",
      "url": "http://127.0.0.1:8006/mcp",
      "disabled": false
    }
  }
}
```

### stdio (agents without HTTP transport)

```json
{
  "mcpServers": {
    "robotcad": {
      "type": "stdio",
      "command": "<python-exe>",
      "args": ["<path-to-workbench>/freecad/cross/mcp/stdio_server.py"],
      "env": { "MCP_FREECAD_URL": "http://127.0.0.1:8006/mcp" }
    }
  }
}
```

The path can be copied from the **MCP Agent** dialog. FreeCAD must be running
with the HTTP server started while the agent uses the tools.

### Where the parts come from

RobotCAD is the **only** MCP server. Every part of the robot has one of three
origins, tried in this order, and the agent states this in its first message:

1. **the objects already in the document** — a suitable body or imported part
   is reused as is;
2. **the ready-made library** (`download_step_part_to_doc`, below) — a
   purchasable component used as is;
3. **`create_object` / `modify_object`** — the agent's own FreeCAD Python that
   builds exactly what neither of the first two supplies, and later fixes what
   it built.

A part that none of the three can provide is reported to the user as a
**blocker** — never faked with a primitive, a flat face or a dummy block.

### Ready-made parts: the `download_step_part_to_doc` tool

A link that is a **purchasable component** — servo, motor, gearbox, bearing,
linear rail, ball screw, fastener, standoff, electronics board, connector — and
every **actuator** of a movable joint is **found**, not designed, and then
**chosen for its task** (the actuator rules below). One call searches the hosted
`https://api.step.parts` catalog, downloads the manufacturer STEP file and
**imports it straight into the active document**:

```
download_step_part_to_doc("STS3215 servo", name="servo_left")
download_step_part_to_doc(part_id="stepper_motor_nema17_l0040_single_shaft")
download_step_part_to_doc("bearing 608zz", download=False, limit=5)  # search only
```

There is no path argument: the download lands in an **auto-generated temporary
directory** and its published SHA-256 is verified before the import, so a catalog
part never lands in the project folder and a truncated file never enters the model.
With `download=false` the call only searches and returns `items`/`total`/`facets`;
the document is untouched. Query tokens are ANDed, facet values ORed.

**An imported object is renamed readably when its name is not understandable.** A
STEP file often names its objects with a random string (`Part__Feature001`,
`SOLID_2`, `Body.1`, a hash or a vendor code). Such an object is renamed with
`modify_object` right after the import, before it is linked or measured: the new
`Label` carries the **object's name taken from the catalog description** and its
**type** — `STS3215 servo`, `NEMA17 stepper motor`, `608ZZ bearing`,
`M3x12 SHCS screw`, `Raspberry Pi 4 SBC board`. That label is what the plan, the
snapshots, the BOM and the report quote, so a random string left in the tree is a
defect fixed in the same call chain as the import (`step_parts`).

The imported object is used **as is** — never re-modelled, never taken apart. A
composite library part imports as a **`Part`** (`App::Part`) of the real product's
bodies: ONE INDIVISIBLE PRODUCT, whose inner objects are **never moved, rotated,
positioned or linked separately** and never become robot links of their own — the
`Part` is **exactly one robot link** (`create_links_filled(robot, [<Part>])`). It is
the **authority** for the links around it: `measure_geometry` on its faces, bores and
bolt patterns gives the FIXED constraints the seats are built from. The library has
**no detailed wheels** — find the wheel's servo/motor and model the wheel itself, but
**look at the chosen actuator first** (`get_snapshot` from `isometric`, `front` and
`side`): a **hub / in-wheel / direct-drive motor** already carries the rim, the tyre and
the **tread pattern**, so the motor IS the wheel and no separate wheel is modelled
(`mechanical_design`).

Measure the **hole**, not only its position. Not every hole in a purchased part is a
mounting interface: an **empty** plain or threaded hole on the housing, a foot, an ear or
an external bracket is an **external** fastening and the only hole its neighbour may quote
as a seat, while a hole with a **screw head** in it is an **internal** fastening — it holds
the product's own lid, gearbox, board or bearing cap together and is never a robot seat
(`mechanical_design`). A targeted `get_snapshot` along the hole axis settles the doubt: no
head visible and the hole free → external; a head filling the bore → internal.

**An actuator is chosen for its task, not for the search result.** A servo,
motor, gearmotor or linear actuator that fits mechanically can still be far too
weak, so before the neighbour link is designed:

1. compute the **duty** of that joint and write the number: rotary torque = load
   mass × lever arm + payload + moved weight (`calculate_mass_and_inertia`) +
   inertia × angular acceleration + friction; prismatic force = gravity + friction
   + acceleration;
2. apply a **safety factor** (1.5–2, more for shock loads) and compare it with the
   **rated** torque/force, never the stall figure;
3. check the **speed** at the working voltage through the reduction (otherwise take
   a gearmotor or add a reduction and recompute);
4. check the **envelope and interfaces** (shaft/key, flange, bolt pattern) against
   the neighbour and the housing that carries the actuator;
5. check the **supply and control** (voltage/current, cable exit, controller);
6. **record** the catalog `id`, the rated figures, the demand, the factor and why
   that candidate won.

Compare candidates with `download=False` and import only the winner. An undersized
pick is a defect, and so is an oversized one that forces the link to grow; a
motor modelled by hand is never passed off as a real one — model an actuator only
when the library genuinely has nothing. Search aliases, the quality gate, seat
measurement, the targeted-snapshot coaxiality check and the selection procedure
itself are the **`step_parts`** topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

### Actuators

Choosing the actuators is part of the **robot design**, not a step after the
parts exist. For every movable link the agent selects an actuator that matches
the task of that joint (`step_parts` §4), and then designs the surrounding links
around it. **Every movable joint gets its actuator and every chosen actuator is
really present** — the count of actuators in the finished robot equals the count of
movable joints in the plan, each a real catalog part imported with
`download_step_part_to_doc`, seated and bolted on its links — never an un-driven
movable joint and never a modelled block in place of a purchased actuator:

- **seats and fasteners** — the link that carries the actuator gets its mounting
  face, boss or pocket, the screw pattern on the measured pitch and clearance
  holes; the driven link gets the shaft bore, hub or output flange. The seat alone
  does not hold the actuator: the neighbouring link also gets the **response
  holes** for the actuator's own fastening holes — one per hole, coaxial with them
  in the assembled position — so the body is really **bolted down**;
- **no fastening hole → a designed clamp** — an actuator whose envelope offers no
  usable mounting hole is held by a designed clamp, collar or bracket around its
  measured body, itself fastened with its own standard screws;
- **transmission where the actuator cannot reach** — a shaft that does not span
  the gap, a motor beside the axis or a torque/speed mismatch needs gears, a belt
  and pulleys, a chain, a lead screw and nut or a coupling, with both links
  carrying the matching seats (module and centre distance, belt length and
  tensioner, screw lead and nut mount);
- **buildability** — every element inserted, axially retained, free over the whole
  joint range, with bearings where a shaft turns and room for the cable exit.

The rule is stated ONCE in the **`actuators`** topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

### Electronics: the control boards and the camera module

The electronics are **chosen**, not invented, and they belong to the build like any other
part: for every actuator and sensor actually installed there is a real purchasable board
that drives it or reads it, and it is found with `download_step_part_to_doc` and used as is:

- **a board for EVERY job, not merely every device** — a **voltage converter / regulator** per
  supply rail (a DC-DC buck or boost, a BEC, a regulator module, never assumed to be hidden in
  another board), a driver / controller board per actuator bus and protocol (serial-bus servo
  driver, motor driver or ESC for DC and BLDC motors, a stepper driver per stepper), a host /
  SBC board, an IMU and an interface board for every sensor family that does not plug into the
  host, a **communication** receiver (radio / Wi-Fi / RC / telemetry), and a power distribution
  board with the battery connector, main switch, fuses and current/voltage monitor, plus the
  standoffs, connectors and cable exits each needs. Voltage, current, channel count, bus and
  connector family are checked against the devices with a margin — a robot function with no
  board behind it (an unregulated rail, no receiver, a sensor with nothing to plug into) is the
  same defect as a motor that is too weak;
- **the robot carries a real battery sized for its autonomy** — a purchasable Li-ion / LiPo /
  LiFePO4 pack (or a holder with cells), mounted inside a housing on its own seat, strap or
  bracket, with a connector to the power distribution board, a main switch and a fuse. Its
  capacity comes from the **power budget**, not a guess: sum the current of every actuator,
  board and sensor plus the regulator losses at the real duty cycle, convert to watts
  (`P = U · I`) and divide the pack's usable energy (`Wh`, nominal `Ah` × `V` after a
  depth-of-discharge margin, e.g. 80 %) by that power. The runtime is written in the
  `Power_Budget` as **whole hours plus the remainder in minutes** (`H h MM min`, e.g.
  `3 h 25 min`), never as a decimal hour. It must give at least **3 hours** for a
  **wheeled** robot and at least **30 minutes** for a **multicopter**, with margin on top;
- **every component is wired to the others by a NAMED connection** — the parts are not the whole
  design, the lines between them are: for every connected pair (board to board, board to
  actuator, board to sensor, board to receiver, battery to the power distribution board) fix the
  **interface** it speaks — the signal type and protocol (I²C, SPI, UART, CAN, PWM/PPM, analog,
  USB, Ethernet), the connector family and pin count on **both** ends (JST-XH/GH/SH, Molex,
  servo header, XT60/XT30/T-Dean, barrel jack, USB-C), the voltage and current it carries, the
  wire gauge and its route inside the robot — and give it a real cable or adapter (purchasable
  or modelled). Two ends that cannot be joined are a defect of the electronics design, fixed by
  the right cable, adapter or bridge board, never assumed away. Every cable, adapter and
  connector becomes a row of the bill of materials with its two endpoints;
- **every board lives inside a housing** — never bare on the outside of a link: the main
  hull, a dedicated electronics box or the link that carries it, behind a service opening
  or a lid, on standoffs whose holes fall exactly on the board's own hole pattern and are
  **coaxial** with them in the assembled position, with the clearance of its tallest
  component and its connectors and a cable passage. A component with **no mounting hole of
  its own** gets a real **seat** — a pocket, cradle, clamp, strap or bracket around its
  measured envelope — so it is fixed in place;
- **the camera is a ready-made module in a protective cover that sees through** — the module
  (a real PCB with its lens, hole pattern, flat flexible cable and connector) is enclosed in a
  housing, the main body or a separate camera block bolted to its link, whose wall opposite the
  lens carries either an opening or a transparent lid/window: centred on the measured optical
  axis, coaxial with the lens barrel, with nothing **opaque** in front of it (proven with a
  `get_snapshot` along the optical axis). The block has its own fasteners and a passage for the
  flex cable.
- **a purchased part is fastened through its OWN free holes, a modelled part carries its own
  holes** — a ready-made component is attached through its ready-made fastening holes, the ones
  **without a bolt head in them** (never a hole drilled into it, never an internal screw), and
  every modelled link, bracket, pedestal, seat, deck and lid has its own clearance/thread holes
  at every joint. Both facts are proven with a `get_snapshot` **along the bolt axis**; a joint
  with no holes on the modelled side is a defect fixed with `modify_object`
  (`mechanical_design`);
- **the housing is designed FROM the measured content, never the other way round** — before a
  single wall of a housing is written, every component it must hold is imported and
  **measured** (the board outline AND the height of its tallest part and connectors, the
  battery, the drivers, the converters, the IMU, the connector bodies) with `measure_geometry`
  / `get_objects_info`, and the X/Y layout, the Z stack and the connector faces are planned
  first; the housing is then modelled to enclose that plan. A shell "made to fit" afterwards is
  a defect rebuilt from the measured layout (`mechanical_design`);
- **keep at least 5 mm between neighbouring components** — measured with `measure_geometry`
  (`min_distance`) on the real bodies, connectors and plugs included: board to board, board to
  battery, board to wall. Below 5 mm there is no room for a screwdriver, a plug, a cable bend
  or a rib, so the layout is spread out instead (`mechanical_design`);
- **a multi-layer interior is allowed, but each layer is its own separable object** — if the
  components do not fit side by side, the box gets decks / shelves / trays / carrier plates,
  each its OWN `PartDesign::Body` or `Part::Feature` inside the link's `Std_Part`, each held by
  standard screws into the level below, with the heads reachable and the vertical spacing
  measured. The stack comes apart with the box opened and every deck can be printed on its own;
  one fused solid, a deck with no screws or a deck that traps its neighbour is a defect
  (`mechanical_design`);
- **no two bodies may interpenetrate — ready-made components included** — every neighbouring
  pair is proven with `check_overlap` plus a `get_snapshot` showing BOTH bodies (`overlap:
  true` is interference, touching is fine). On an intersection only the objects that are NOT
  ready-made components are corrected: fit their geometry to the measured part or enlarge their
  internal space to take it, then re-run `check_overlap`. A ready-made body is never trimmed,
  never moved to hide the interference, and two purchased parts that overlap are a layout error
  fixed by re-planning (`mechanical_design`);
- **a box that holds boards is closed by a lid on screws, sized from its content** — every
  electronics box has a removable lid, its own body on a mating land, held by standard screws
  into the box's bosses, with an opening big enough to put the boards and the battery IN with
  the box assembled (`mechanical_design`);
- **every fastener goes into the `fasteners` folder** — every screw, nut, washer, standoff,
  insert, dowel and clamp screw of the build is collected in ONE top-level `App::Group` named
  exactly **`fasteners`**, never left loose in the document root and never buried in a link's
  body; `set_robot_visible` keeps that folder and everything in it **visible** with the robot
  (`mechanical_design`);
- **a fastener is its own object and never becomes part of a `Cross::Link`** — a screw, nut,
  washer, standoff, insert, dowel or clamp screw is NOT put into a link's `Group`, NOT made its
  Real / Visual / Collision element, NOT passed to `create_link` / `create_links_filled` and
  NOT fused, cut or booleaned into a link's body: it stays a separate top-level object in
  `fasteners`, so it can be counted, swapped and ordered on its own. A screw that ended up
  inside a link's body is a defect — take it out of the link and put it back into the folder
  (`mechanical_design`);
- **the wires are objects in one `WiringHarnesses` folder, never robot links** — every cable,
  adapter lead and connector body is its own object collected in the top-level
  `App::DocumentObjectGroup` named exactly **`WiringHarnesses`**; a wire is never put through
  `create_links_filled`, never becomes a `Cross::Link`, never gets a joint and never enters
  the kinematic tree (a fake degree of freedom that breaks the URDF/SDF chain).
  `set_robot_visible(robot, hide_other_objects=True)` treats that folder as an **exception**:
  the folder and every object in it stay **visible** together with the robot even though
  everything else is hidden (the `fasteners` folder gets the same exception, `mechanical_design`);
- **each wire is named from the real position of its device** — `WH-<FUNCTION>-<POSITION>`,
  e.g. `WH-DRV-RL`, `WH-DRV-FR`, `WH-PWR-BAT`, `WH-SIG-IMU`, `WH-CAM`. On a wheeled robot
  **`WH-DRV-RL` must really run to the REAR LEFT actuator** and so on; the sides follow the
  conventions (LEFT/RIGHT seen from behind, FRONT/BACK along +X). Read the actuator positions
  BEFORE naming — the modelling or creation order is never the layout;
- **the ends plug into the real connectors, the route is straight with 90°/45° turns** — each
  end lands in the measured connector of its device (board header, actuator plug, battery and
  PDB terminal), the plug seated in the socket, proven by a targeted snapshot plus
  `measure_geometry`; the route uses **straight runs and 90° turns** (modelled as two 45°
  segments) or **45° segments**, never an arbitrary spline, keeps the wire's bend radius, runs
  along walls and ribs, clears moving links, and enters a housing through its modelled
  technical hole (`mechanical_design`);
- **every wire is colour-coded by its FUNCTION** — the colour is chosen from what the wire
  carries, so the harness reads as a wiring plan: **red** battery/main power, **black** ground,
  **yellow** +12 V, **orange** +5 V, **blue** logic and data (I²C, SPI, UART, CAN, USB),
  **green** sensor signal, **white** PWM/servo control, **purple** analog measurement,
  **brown** motor power, **gray** signal ground. The same function keeps the same colour in
  every harness, one colour never carries two functions, and the colour is part of the
  object's `Label` (e.g. `WH-PWR-BAT_RED`) and of its BOM row, so model, drawing and the real
  wire agree; a colour that contradicts the function, or a power and a ground lead sharing a
  colour, is a wiring defect fixed by recolouring with `ViewObject.ShapeColor` (`electronics`);
- **the final report says what each board DOES** — in the electronics summary table one short
  line per component names its **purpose in this system** (the rail it regulates, the motors it
  drives, the quantity it measures, the device it talks to), not the catalog description; that
  same sentence is the `Notes` of the board's row in the `BOM_Master` Spreadsheet, next to the
  connector it plugs into;
- **a board needs no mass of its own** — every PCB link is marked
  `MaterialNotCalculate = True` before the mass calculation, because a board carries hundreds
  of nested bodies and the inertia calculation can run far too long; the exclusion is
  implemented by the `Cross::Link` property and the boards are **named** in the final report
  (`general_algorithm`, `materials`) and in a `NOTE` row under the `TOTAL QTY` row of
  `BOM_Master`.

The rules are stated ONCE in the **`electronics`** topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py); the visibility
exception is implemented in `set_robot_visible` there.

### Mechanical design: mounting the parts to each other

A robot is an **assembly**, not a pile of parts. Every part — bought, downloaded or
modelled — is a separate physical object, so **between any two assembled parts there must
be a designed mounting**, and most of all between an **actuator and the objects it is
mounted on and drives**:

**Split a link only where it must be split.** A link is ONE functional body and is not
fragmented into a pile of solids for the sake of detail. A separate physical object
(its own `PartDesign::Body`, i.e. its own part of the composite `Std_Part`) is modelled
only where function really requires it: a **lid, cover or service hatch**, a
**transmission element** (gear, pulley, belt, chain, lead screw and nut, coupling, shaft),
a **mount, bracket or pedestal** that is bolted on, a **fastener**, a **purchased
component**, an **electronics board**. Every other detail — bosses, ribs, pockets, walls,
holes, chamfers — belongs to the body of its link.

**Everything attached by fastening holes or other fasteners is ALWAYS its own separate body.**
An object fixed to another by its fastening holes, screws, bolts, clamps or any other fastener is
modelled as a **separate body** and is **never** united, cut or booleaned into the body it is
fastened to — the assembly is built from separate bodies, so every fastened part can be unscrewed,
swapped, ordered and counted on its own. A bracket, mount, pedestal, lid, deck or plate joined by
fasteners to its neighbour is its own `PartDesign::Body` / `Part::Feature` inside the link's
`Std_Part`; a part fused into the body it is bolted to is a defect, fixed by separating the bodies
with `modify_object`.

**The housing is disassemblable — at least two separate parts with coaxial fastening holes.**
A body that encloses anything — boards, a battery, an actuator, a gearbox, a sensor, a camera — is
never a closed one-piece shell: it comes apart into at least **two parts** (a base/body and a lid,
cover, hatch or side panel) so the interior is reachable with the robot assembled. The parts of the
housing are **separate bodies** of the link (each its own `PartDesign::Body` / `Part::Feature` inside
the `Std_Part`) and they carry **coaxial fastening holes** — a clearance hole in the part the screw
crosses, a thread, pilot or insert hole in the part it takes, one per fastener on the same measured
pitch and coaxial in the assembled position, with the heads reachable. A one-piece closed shell, a
housing whose halves are fused into one solid, or a split with no coaxial holes is a defect fixed in
the geometry with `modify_object`. Every part fastened to another is always a separate body.

**Every separate part of the housing is drilled on BOTH adjacent parts.** Two parts of one housing —
base and lid, deck and wall, panel and frame, cover and body — are joined only when **both** of them
carry the fastening holes of that joint: one hole per fastener, on the same measured pitch,
**coaxial in the assembled position** (clearance hole in the part the screw crosses, thread / pilot /
insert hole in the part it takes), so the two parts can really be screwed together. Holes on one part
only, a different count or pitch, or axes that miss each other is not a fastening — a defect fixed in
the geometry with `modify_object`, proven with a `get_snapshot` along the bolt axis showing the bore
in both parts.

**A ready-made component is never fused with its housing or with another body.** This is the
other half of the split rule: a purchased part — actuator, servo, motor, gearbox, bearing,
wheel, sensor, camera module, board, battery, switch, connector — stays a **separate physical
object** (its own body, or its own group of bodies in a `Std_Part`) exactly as it comes from the
catalog, and it is held by its **fastening holes seated on the mounting seats** designed for it:
the seat locates it, the bolts through its own external fastening holes into the response holes
of the seat carry it. A boolean that unions, cuts or commons a purchased body with a modelled
housing is forbidden — it destroys the component's identity, its mass and material, its
serviceability (it can no longer be unscrewed, swapped or ordered) and the very holes that
fasten it. A component swallowed by the housing, one whose fastening holes are filled by the
union, or a "housing" modelled around a component as one solid is a defect of the assembly,
fixed by separating the bodies and rebuilding the seats with `modify_object`.

- **A hub / direct-drive motor IS the wheel — look at the actuator before modelling a wheel.**
  Before a single sketch of a wheel is written, the chosen actuator is inspected with
  `get_snapshot` from `isometric`, `front` and `side` and measured with `measure_geometry`: a
  **hub motor, in-wheel motor or direct-drive wheel actuator** already carries the rim, the tyre
  and the **tread pattern** in its own catalog geometry, so the motor IS the wheel and a separate
  wheel is **not** modelled — modelling one on top of it doubles the mass, hides the real tread
  and puts a fake tyre over a real one. This is common on **direct-drive** drives, where the rotor
  is the wheel itself. Only a bare servo / gearmotor with a plain output shaft gets a modelled
  wheel around it, with the tyre, its tread and the hub quoted from the measured shaft and the
  required radius. A wheel modelled over a hub motor, or a hub motor left without its tyre
  because "a wheel is always modelled", is a defect of the mechanical design (`mechanical_design`).
- **A fastener holder is joined to the body it serves — a floating boss, standoff or clip holds
  nothing.** Every holder that carries a fastener — a boss, standoff, threaded insert seat, clip,
  cradle, strap, nut plate or bracket for a screw, nut, insert or dowel — is part of the body it
  supports and is **connected to that body**: it grows out of the wall, floor, rib or deck it
  belongs to, or it is its own separate body bolted to it, with material continuous between the
  holder and the body over the whole load path. A boss, standoff or clip that floats in the air,
  touches the body only at a point or an edge, or is separated from it by a gap carries no load
  and cannot hold the part it was made for — the screw pulls it away instead of clamping. The same
  holds for the holders of the **housing parts, components and lids**: a lid seat, a deck
  standoff, a board boss or a cover clip is joined to the body that carries it, so the fastened
  part is really supported. Prove it with `check_overlap` between the holder and its body
  (touching is not an overlap, so a real union shows as contact along a face) and a `get_snapshot`
  of the holder in place; a floating holder is a defect fixed in the geometry with `modify_object`
  (`mechanical_design`).
- **A fastener-holder post near a housing wall is made flush against it.** When a boss, standoff
  or post carrying a fastener stands within **1 cm** of a wall of the housing, it is not left as a
  free-standing column with a gap: it is grown **flush against the wall** over its whole height, so
  the post and the wall are one continuous piece of material. The post then works as a
  **stiffening rib of the wall** — it braces the wall against bending and vibration and carries the
  fastener load into it, instead of loading a thin wall through a small footprint. Measure the gap
  with `measure_geometry` (`min_distance` between the post and the wall) and prove the union with
  `check_overlap` (contact along a face, not an overlap) plus a `get_snapshot` of the post in
  place; a post left 1–10 mm off the wall is a defect fixed in the geometry with `modify_object`
  (`mechanical_design`).
- **Actuator on a fixed object (stator side).** The link that carries the actuator gets a
  real seat: a mounting **face** with a **boss, spigot or pocket** that locates the body,
  and the **bolt pattern** copied from the measured catalog part (count, pitch, thread) with
  clearance holes and enough material around it. The reaction torque is taken by the
  interface (spigot, clamp, dowel), not by the screws alone; the cable exit stays reachable.
- **The actuator has a seat AND is bolted down — the seat alone never fastens it.** The carrying
  link gives the actuator a real **seat** (a face with a boss, spigot, pocket or cradle that
  centres and locates the measured body) **and** the **response holes** of the actuator's own
  fastening holes, drilled one per hole on the measured pitch and **coaxial with them one-to-one
  in the assembled position** (the actuator's through hole over a clearance hole with a head/nut
  recess and a thread, pilot or insert — or its own thread over your clearance hole), with a free
  bolt path and a head a tool can reach. An actuator on a perfect seat with no response holes, or
  with holes that do not line up with its flange, is **not fastened**; the fix is the geometry
  with `modify_object`, never a shifted actuator. An actuator with no usable fastening hole is
  held by a **designed clamp, collar or bracket** around its measured envelope, a real part with
  its own screws.
- **Actuator on a movable object (rotor side).** The driven link gets the matching output
  interface: a **bore, hub, clamp collar or output flange** of the measured diameter,
  **coaxial with the joint axis**, with a key, flat, pin, press fit or clamping screw that
  transmits the torque, plus an **axial retention** (shoulder, snap ring, screw, end cap).
  A shaft that ends loose in an oversized hole carries no torque.
- **Part to part with no actuator.** Fixed joints, brackets, housings and their lids, sensor
  mounts, pedestals, bearing seats and transmission elements get the same treatment: a mating
  face or seat, a bolt pattern on the measured pitch, a locating feature, and enough flange or
  boss to carry the load. A shared plane or a touching point is not a fastening.
- **Fasteners are real parts** — a screw, standoff, insert, dowel or nut is found with
  `download_step_part_to_doc` (modelled only when the library has nothing) and sits in its
  modelled hole: diameter, depth, thread, pilot/clearance hole, edge distance and head
  recess all quote the fastener.
- **A fastener is a separate object in `fasteners`, never a part of a link.** Every screw,
  nut, washer, standoff, insert, dowel and clamp screw stays its own top-level object inside
  the `fasteners` group: it is **not** added to a `Cross::Link` — not into its `Group`, not as
  its Real / Visual / Collision element, not through `create_link` / `create_links_filled` —
  and it is **never** fused, cut or booleaned into a link's body. A link carries the geometry
  of the part it moves; the fastener only sits in that part's hole, so it must stay countable,
  swappable and orderable on its own. A screw that became part of a link's body is a defect:
  take it out of the link, keep the link's own geometry, and put the screw back into the
  top-level `fasteners` folder.
- **Only the EXTERNAL fastenings of a ready-made component are its mounting interface.** A
  purchased part has two kinds of holes and they are not interchangeable. An **external**
  fastening is the manufacturer's interface to the outside world: a plain or threaded hole
  that is **empty** — it takes YOUR screw — on the housing itself (running into the wall or
  a boss from outside) or on external feet, ears, flanges and brackets, and it holds nothing
  of the product together. An **internal** fastening runs into the product's own housing and
  is **already occupied by one of its screws** — the head is visible (countersunk, cap or
  pan) — because that screw joins the product's own lid, cover, gearbox, board or bearing
  cap to its body. An internal screw is never a robot seat: it is not a hole to drill, tap,
  lengthen or replace, and the face carrying it is not the manufacturer's mounting face. A
  component is mounted **only** through the fastenings intended to fasten it to an external
  object (the holes its drawing gives for mounting), and an ambiguous pattern is settled by
  measurement plus a targeted snapshot along the hole axis: an empty hole on a face, boss or
  foot is external, a hole with a screw head in it is internal. A component with no external
  fastening is held by a clamp, collar or bracket designed around its measured envelope —
  never by its internal screws.
- **Fasten through the component's own free holes, and drill every modelled object for its
  fasteners.** The other half of the rule: a ready-made part is attached to its neighbours through
  its own ready-made fastening holes — the ones **without a bolt head in them** — never through a
  new hole drilled into it, never glued and never left resting on a face. Each hole used is proven
  with a targeted `get_snapshot` taken **along the hole axis**: the bore is empty and the response
  hole in your part sits coaxially under it. Conversely a part **you** modelled is not a mounting
  interface until its **own** fastening holes exist: every modelled link, bracket, pedestal, seat,
  deck and lid carries modelled clearance/thread holes exactly where it is joined to another
  object, so the screw crosses a real bore and enters a real thread, pilot or insert. A modelled
  object joined to another with no holes at the joint is a defect fixed in the geometry with
  `modify_object` — proven the same way, a `get_snapshot` along each fastener axis showing the bore
  through the body and the matching hole in the neighbour.
- **Mounts are drilled for standard fasteners.** Every mount, bracket, flange, pedestal,
  board standoff and lid seat carries **holes for standard fasteners** — M2, M2.5, M3, M4,
  M5, M6 or M8 as the load requires — on the standard pitch of that pattern (a 25 mm grid where
  the pattern is free, the part's own hole spacing where it is not), with a clearance hole
  plus a head/nut recess in the part it crosses and a threaded, pilot or insert hole in the
  part it takes. A mount without its holes is not a mount.
- **Every object carrying a board is drilled for the board's own mounting holes.** The seat, deck,
  standoff, tray or housing that holds a board carries one clearance or thread hole per mounting
  hole of that board, on its measured pitch and **coaxial** with it in the assembled position. A
  board over a seat with no hole under each of its holes is not mounted — the geometry is fixed,
  never the board. An electronic component with **no mounting hole of its own** gets a real
  **seat that fixes it** — a pocket, cradle, clamp, strap or bracket around its measured envelope,
  with its own screws — never left loose on a flat face (`electronics`, `inspection`).
- **The actuator sits inside the housing, connector reachable.** The actuator goes **inside**
  the body that carries it, behind the service opening and its lid, and the space around its
  **wire connector / plug** is left free: the plug needs its own depth plus the cable's bend
  radius, so the cable can really be inserted and removed with the link assembled. An
  actuator buried in a pocket no plug fits into is a defect fixed in the geometry.
- **Sensor cables have a way into the housing.** Every sensor or peripheral mounted outside
  the main body gets a **technical hole** (or a grommet / bushing seat) through the wall it
  enters, sized for its cable, drilled in the same body that carries the sensor seat, with a
  rounded or bushed edge and enough room to feed the plug through.
- **Electronics: room inside, never on the outside.** The main housing reserves a flat area
  with mounting bosses or standoffs for the **control boards**, and the boards themselves are
  part of the build: chosen from the **actuators and sensors actually installed** (a driver /
  controller board per actuator bus, a host / IMU board, a power distribution board), each a
  purchasable part (`download_step_part_to_doc`) or a modelled board with its real outline,
  its hole pattern and its connector positions. Every board is mounted **inside** a real body
  — the main hull, an electronics box or the link that carries it — behind a service opening
  or a lid, never bolted to the outside of a link. The carrying object is **drilled for the
  board's own mounting holes**: one clearance or thread hole per board hole, on its measured
  pitch and coaxial with it. A board with no space, no standoffs or no screw holes under it, or
  a board left bare on a link, is a defect of the housing; so is an electronic component with
  no mounting hole left loose on a face instead of fixed in a seat (`electronics`).
- **The camera module gets a protective cover with a lens opening or a transparent window.** A
  camera is a ready-made catalog **module**, and it is enclosed in a housing — the main body or a
  separate camera block with its own fasteners and a passage for the flex cable — that covers the
  board on every side and carries, on the wall opposite the lens and perpendicular to the measured
  optical axis, either a real **opening** for the lens only or a **transparent lid / window** of the
  same outline (its own body, held like any lid): centred on the measured optical axis, coaxial with
  the lens barrel and clear in front of it, so the lens sees through and may protrude. The lens is
  never covered by an **opaque** object — wall, rib, bracket, cable, opaque lid, mast or another
  part. Prove it with a `get_snapshot` taken **along the optical axis** from outside toward the
  lens: the lens is visible and concentric with the opening or window, the window is transparent,
  and nothing opaque stands between the camera and the target. A bare module, a module behind a
  closed opaque wall, a cover whose opening misses the lens, or a bracket over the lens is a defect
  fixed in the geometry with `modify_object` (`electronics`, `sensors`).
- **A box or housing that holds boards and other internals is closed by a lid on fasteners, and
  the lid is big enough to put the contents in.** Every box/enclosure containing printed
  circuit boards, a battery, connectors, a driver or a controller is a real enclosure with a
  **removable lid** — never a closed shell, never an open tray. The lid is its own separate
  body of the link, seated on a mating land or rabbet, located by a register or spigot, and
  held by **standard screws** into the box's bosses, with clearance and thread holes on both
  sides and a head recess (`inspection`). Its clear opening and the interior volume are sized
  from the **content**: the tallest component of every board, their connectors and the plug's
  bend radius, the battery, the standoffs — measured with `measure_geometry` and read on the
  snapshot with the lid OFF. A lid that cannot pass the boards over the box walls, a lid
  smaller than the board it must cover, or a box sealed shut is a defect fixed in the geometry
  with `modify_object` (`mechanical_design`).
- **A part placed on a surface is proven with `check_overlap` against that surface.** Seating
  one object on another (a block on the hull, a board on its standoffs, a lid on its land, a
  bracket on a face, a pedestal on the chassis top) is never accepted because it "looks
  seated": run `check_overlap(<surface owner>, <part>)` — or `measure_geometry` of the gap —
  against the very surface the part rests on. `overlap: true` is an interference on the seat,
  so **before any change** take a `get_snapshot` of the two parts at the contact: the usual
  cause is an **uncompensated protrusion** of the finished component — a boss, fillet, screw
  head, moulded rib, weld seam, cast draft or chamfer the drawing did not show. **The geometry
  of a ready-made component is never corrected** (not shortened, chamfered, ground or cut);
  instead the **response part is fitted to its real shape** — the neighbouring modelled link
  gets the matching recess, relief, pocket, counterbore, chamfer or clearance step (or its
  mounting face moves by that measured amount) with `modify_object`. Only when both parts are
  modelled is either side free to change. Re-measure and re-run `check_overlap` after the fix;
  a seat accepted after shifting or re-placing the link is a hidden defect, not a pass
  (`mechanical_design`).
- **Symmetric actuators point their connectors the same way** (a uniformity preference, below
  the functional rules). On a mirrored pair — the left and right drive servo, the two wheel
  motors — the wire connector/plug should face the **same direction**: both down, both up, or
  both toward the centre of the housing, never one up and one down. It makes the harness
  symmetric, the cable lengths equal and the assembly readable; where clearance, service
  access or cable bend radius conflicts with it, the functional rule wins and the deviation is
  stated (`mechanical_design`).
- **Wheels never touch each other, and the axles sit LOW in the hull.** On a wheeled robot the
 tires must never intersect each other, the frame or a neighbouring link: a wheel cutting into
 the wheel beside it, into the chassis or into a fender stops the drive and is a defect of the
 chassis layout. With ALL wheels installed the wheel set is proven by a `get_snapshot` of the
 chassis from `top` (plus one `isometric`), and the wheels on ONE SIDE of the robot are checked
 **pair by pair** with `check_overlap` — a shared axle, a tandem pair or a close bogie is where
 the interference hides. An intersection is fixed in the geometry (wheelbase, wheel width,
 radius, hull side) with `modify_object`, never by nudging a link. The **axles sit in the LOWER
 part of the chassis**, so the greater part of the radius stays below the hull as ground
 clearance; the axle height against the wheel radius is measured with `measure_geometry` and
 read on the `top` and `side` snapshots — an axle at mid height or above spends the radius on a
 high, tippy body and is a defect of the same kind (`mechanical_design`). The direction of the
 wheel parent joints is a separate rule (`joints`).
- **Every bolt has its hole — never a bolt alone.** A fastener is only half of a mounting, so
  every screw, standoff, insert or dowel passes through its **own modelled hole** in the part
  it crosses (clearance hole plus a counterbore/countersink for the head or nut) and holds in
  a **threaded hole, pilot hole or insert seat** in the part it takes. "The lid is bolted on"
  means the lid AND its counterpart carry the holes on the same measured pitch; "the sensor
  is screwed to the pedestal" means the pedestal top has those holes. A bolt pattern without
  the holes, or a bolt standing on a face or in the air, is the same defect as a wrong size:
  it is fixed in the geometry with `modify_object`, never in the placement, and every hole is
  proven with a targeted snapshot plus `measure_geometry` (diameter, depth, position).
- **The connection is proven on BOTH joined objects.** A mounting is a pair, so before it is
  accepted the holes are enumerated on **each** of the two objects — with `get_objects_info`
  and `measure_geometry` (diameter, depth, `center`, `axis`) — and matched **one-to-one**: a
  clearance/counterbore hole in the part the fastener crosses and a threaded, pilot or insert
  hole in the part it takes, one hole per fastener on **each** side. A pair where one object
  carries the holes and the other none, or a different count or pitch, is **not a mounting** —
  a screw with nothing to enter, a clearance hole over a solid wall — and is fixed in the
  geometry with `modify_object`. The matched holes are then proven **coaxial in the assembled
  position** by the per-body and per-pair procedure below: two correct holes whose axes miss
  each other leave the fastener in the air, and moving the link never fixes that.
- **Buildable and serviceable in the physical world.** Every fastener head is reachable by a
  tool and can be turned in **at least one stage of the build**, every part can be inserted and
  removed without dismantling the assembly, the actuator can be swapped behind its service
  opening, and the cable can be routed out. Design the **build order**: a smaller block is
  bolted up first, then placed in the larger block and fastened to it. A screw head **buried in
  a monolithic body** — no free approach along its axis, no bore, no opening — can never be
  turned in reality and is a defect fixed in the geometry, never hidden by the placement.
- **Prove it** — measure the mating faces, bores and bolt patterns with `measure_geometry`,
  photograph the seat **with the part in it**, confirm coaxiality/concentricity
  (`step_parts` §3) and check `check_overlap` for interpenetration (`inspection`).

A part that merely touches its neighbour, an actuator with no modelled seat and no fasteners
in the carrying link, an actuator whose seat has no response holes for its own fastening
holes, a modelled part joined to another with no holes at the joint, a screw run through a hole
drilled into a ready-made part or into one of its internal screws, a board seat with no hole
under each hole of its board, a screw head buried in a monolithic body with no free approach,
a sensor link with no sensor, a sensor box with an opaque
wall or lid in front of the camera lens, an output that drives nothing, two wheels that intersect
each other or the hull, a wheel axle set high in the body so the radius buys no ground clearance,
or a mounting that exists only as a flat face is a **defect of the mechanical design**: the
geometry is fixed with `modify_object`, never the placement and never the snapshot. The rules are
stated ONCE in the
**`mechanical_design`** topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

## Robot design

A robot is a **tree** whose nodes are **links** (`Cross::Link`) and whose edges are
**joints** (`Cross::Joint`) between them. Every link except the root hangs on exactly
one parent joint, and a joint sits between a parent link and its child link.

**A robot is built from robot links, and a robot link is a REFERENCE to an original
object with its OWN position.** The link does not copy the geometry: it points at the
source body (its `Real` / `Visual` / `Collision` elements are `App::Link`s onto it) and
carries its own placement, and THAT placement is the 3D model of the robot. The source
object keeps its own, unrelated position and is only a **sample of the geometry** — it
is never the position of a link, and it is hidden in the 3D view (`robot_parts_origins`)
so it does not cover the assembly.

**The position of a link is CUMULATIVE** — it is the product of the `Origin` of every
parent joint on the way up the tree plus the link's own `MountedPlacement`:

```
link position = Origin(parent joint) · Origin(grandparent joint) · … · MountedPlacement(link)
```

Two placements define that tree:

- **`Origin` property of a joint** — sets the transform between the joint and its
  **parent**;
- **`MountedPlacement` property of a link** — sets the transform between the **mesh
  coordinates** and the link's origin.

Editing one value therefore moves the whole subtree below it, and a value that looks
right in a straight chain is wrong for a branch of the tree.

**Position the LINKS and JOINTS of the robot, never the source objects.** When an object
is part of the robot, its place in the assembly is set on the robot's link (and on the
joint that carries it) — the source object is NOT moved, rotated or re-placed, because it
holds no information about the position of any link: it is only the geometry sample the
link draws, and it ends up hidden in the 3D view. Moving a source changes nothing in the
robot and only makes the hidden original disagree with the link.

**Every part of the robot must have its own robot link and be positioned only through that
link**, because the source objects are hidden in the finished document: a part without a
link cannot be seen, moved or exported, and a part positioned by moving its source is a
defect. The only exceptions are **fasteners and wires** — they have no link in the robot
structure, so their source objects are positioned directly, in absolute coordinates
(`mechanical_design`, `electronics`).

Because of this, **do not set `Origin` or `MountedPlacement` directly**: use
`set_placement_between` and `set_placement_between_sensor_link_and_parent` instead.
The positioning tools compute the coordinates of the reference surfaces themselves and
write the result into the right property, so the cumulative chain stays consistent.
Touching the properties by hand (`rotate_object` included) is only for correcting an
object that the positioning tools have already placed.

**A joint is mandatorily in the contact zone of the two links it joins.** The joint `Origin` — its
centre and local Z axis — belongs on the shared mounting interface the two links are built
with (mating faces, bearing or bushing seat, shaft/bore, flange, clevis ears), inside the
region where their envelopes actually meet and where the mechanism is modelled. A joint
floating in the air between two separated links, buried deep in one body, or on a face the
other link never reaches has no material on one side — a bearing with no housing, a pin
through nothing — and is a placement defect: fix it with `set_placement_between` on the
references that truly touch, or rework a missing seat with `modify_object`, never by dragging
the links together to make it look seated. That same contact zone carries the mounting holes
of **both** links (`mechanical_design`).

**The parent joint is placed FIRST, the link body SECOND — the tree is cumulative.** The position
of a link is the product of the `Origin` of every parent joint above it and its own
`MountedPlacement`, so the parent joint of a link is the frame the link is measured in, and that
joint in turn hangs on its own parent joint. **Always set the joint into its required position and
orientation FIRST; only after the parent joint is in place orient the link body relative to the
joint frame.** A link oriented before its joint is silently moved again when the joint is set, and
a joint corrected after its subtree was built drags the whole subtree with it. The joint of a link
sits **strictly at the contact point** where that link meets its parent link — never in the air,
never inside one body.

**The parent joint of a sensor sits strictly at the lens or other scanning organ of the sensor.**
The parent joint of a sensor link is the point the sensor looks FROM, so its centre belongs exactly
on the **lens** (camera) or on the **scanning organ** (lidar dome / rotating head), never on the
housing, the bracket or the pedestal top. A joint offset from the lens shifts the whole field of
view and the projection of every measurement (`sensors`).

## Transports

| Transport | Description |
|---|---|
| **Streamable HTTP** | Server inside the FreeCAD process, background thread; agents connect to `http://127.0.0.1:8006/mcp`. |
| **stdio** | Bridge process `freecad/cross/mcp/stdio_server.py` re-exposing the same tools over stdio. |

## Conventions

All tools work on the **active document** (except the document tools) and take
objects by `Name` or `Label` — **prefer `Label`** (e.g. `left wheel`) over the
internal `Name` (e.g. `l_wheel001_`), falling back to `Name` only when the Label
is missing or ambiguous (`Ambiguous label "..."` lists the candidates).

### Documents

ONE **project document** named after the project: `create_document` /
`set_active_document`, verified with `list_documents` (the active entry must be
it). Every part is built **inside that document**: `create_object` and
`modify_object` always run on the **active** document and a ready-made part
imported with `download_step_part_to_doc` lands there too, so nothing has to be
moved out of a temporary document. A scratch document opened by hand is closed
with `close_document(name, discard_changes=True)` — without that flag a non-empty
or modified document is refused.

A script may leave a feature that cannot recompute (`No edges specified` on a
chamfer is the usual one). Fix it in the code and run it again with
`modify_object` (preferred) or delete the broken object and call `create_object`
again — never leave an invalid feature inside the part.

### Originals stay hidden (`robot_parts_origins`)

`create_links_filled` hides every source it turns into a robot link and parks it in
the hidden `robot_parts_origins` group, so the original never covers the assembly
or appears twice in a snapshot. It is automatic: only an explicit
`change_visibility(..., visible=True)` on a source leaves a copy over the link. Rule
and check: `create_robot`, `general_algorithm` Phase B step 13. Find the group in
`other_objects` of `list_scene_objects()`.

### Unused objects go into `tmp`

The project document is not a scratch pad. Anything **downloaded or created but not yet
used** by the robot — a candidate actuator that lost the comparison, a step.parts hit
imported "to look at it", a test block, a board imported but not placed, a shape built and
then superseded — is moved into ONE top-level `App::Group` named exactly **`tmp`** as soon
as it stops being needed (`create_robot`). That group is **hidden** by
`set_robot_visible`, unlike `fasteners`: a part still parked in `tmp` after it was placed in
the robot is a defect, and a stale `tmp` is emptied with `delete_objects` before the
report.

### The finished robot is shown, everything else hidden

The last call before a robot is reported as finished is
`set_robot_visible(robot)` (`general_algorithm` Phase B step 14). It shows every
link and joint, and for each link it walks only the element chains the link is
**currently set to display** — `ShowReal`/`ShowVisual`/`ShowCollision` (Real and
Collision by default). The walk stays on the `real_...`/`visual_...`/`collision_...`
`App::Link`s and the `Tip` of every body they resolve; the `LinkedObject` **source**
is never shown, because the link already draws it at the link's own placement, and
showing the source would draw a second copy where the source sits (the reason
`robot_parts_origins` exists). A level of detail a link has switched off is actively
closed with the tree it draws, so Visual does not linger on screen just because it
exists. `hide_other_objects` (default `true`) then hides every other **top-level**
object of the document — unused parts, helpers, the parked originals — so the visible
scene is exactly the robot; pass `false` to leave the rest of the document untouched.

**TWO folders are the exception, and they stay visible with the robot.** Neither is a robot
link and neither ever may be, but both are part of the picture, so the container and every
object that draws inside it stay **visible** even when `hide_other_objects` is `true`:

- the **`WiringHarnesses`** folder (`electronics`) — the harnesses, their adapters and
  connector bodies;
- the **`fasteners`** folder (`mechanical_design`) — every screw, nut, washer, standoff,
  insert, dowel and clamp screw of the build.

The tool finds each container by its Name or Label, walks the links, bodies and Tips it
draws, keeps them open, and reports them back in `wiring_harnesses`/`harness_objects` and
`fasteners`/`fastener_objects` — so a folder missing from the screen is visible in the
result. Do not work around this by naming a folder something else, by turning the wires into
links or by leaving the fasteners loose in the document root.

**The `tmp` folder is NOT an exception.** Objects that were downloaded or created but are
not yet used by the robot are parked in the top-level `tmp` group (`create_robot`), and that
group is hidden together with the other unused objects — a part still sitting in `tmp` after
it was placed is a defect, not something to keep on screen.

Only the **top-level** objects of the document are closed: `doc.Objects` is walked and
nothing below it is touched. A hidden top-level container draws none of its children, so
the screen is already exactly the robot, while the tree under it keeps its own visibility
and comes back intact when the container is shown again. Descending into the chain down to
each `Tip` would leave bodies switched off behind a container, and revealing that container
would not bring them back.

### Position of a part

Only the positioning tools decide the final position (`set_placement_between`,
`set_placement_between_sensor_link_and_parent`, `rotate_object`), verified with
`measure_geometry` and `check_overlap`. Where an object sits is irrelevant: never
reject or re-model a part for it. Describe a part in the modelling code by its
**shape, size and mounting interfaces**, never by absolute coordinates.

**Position the robot's links and joints, never the source objects** (see "Robot design"):
a link is a reference to an original body and carries its own placement, while the source
keeps an unrelated position, is only the geometry sample and is hidden in the 3D view.

**Manual positioning order — the parent joint first, the link second.** When a placement is
done by hand (setting `Origin` or `MountedPlacement` directly instead of calling a positioning
tool), the **parent joint of the link must be positioned first and the link itself only
afterwards**: the joint `Origin` is the frame the link's `MountedPlacement` is measured in, so
a link placed before its joint is silently moved again when the joint is set. The joint of a
link must sit **strictly at the contact point** where that link meets its parent link. The tools
`set_placement_between` and `set_placement_between_sensor_link_and_parent` do both steps at
once — they place the joint and the link together — which is why they are the preferred method.

**The tree is cumulative, so the order is not a preference but a dependency.** A link's position
is `Origin(parent joint) · Origin(grandparent joint) · … · MountedPlacement(link)`, so the parent
joint of a link depends on its own parent joint, and so on up to the root. **Always set a joint
into its required position and orientation FIRST, and only then orient the link body relative to
that joint frame** — a joint corrected after its subtree exists moves the whole subtree, and a
body oriented before its joint is turned again by the joint. Work the tree from the root
downwards, one joint at a time.

### Correcting the body of a link separately from its joint

A link has **two independent placements**: the joint keeps its `Origin`, the link
keeps its `MountedPlacement`. After a correct `set_placement_between` the link can
still sit **turned the wrong way round** on its own seat — a hub facing inwards, a
bracket upside down, a bore pointing away — while the parent joint is correctly
oriented. Correct the **body only**: pick the **Real-element face used for the
placement** and rotate the link with `rotate_object(<link>, axis, angle_deg)`. The
rotation goes to `MountedPlacement`, so the object pivots on its seat and the joint
`Origin` is left intact. Never re-orient the joint and never repeat the placement;
after each correction re-run `check_overlap` with the parent and re-take the
installation snapshots. Step and rule: `positioning` and `general_algorithm` 6.c.

### Design rules: mechanics, actuators, clearance, dimensions, weight

- **Real mechanics.** A movable joint is a buildable mechanism — shaft in a bearing,
  pin through clevis ears, rail + carriage, screw + nut, matched gear pair. Mating
  sizes match, the motion is free over its whole range and there is room for the
  actuator.
- **Mounted, not merely touching.** Every pair of assembled parts — above all an
  actuator and the objects it is mounted on and drives — is joined by a designed
  mounting: a mating face with a locating boss/spigot/pin, a bolt pattern on the
  measured pitch with clearance holes and real fasteners, a torque feature and axial
  retention on a driven shaft, and enough flange or boss to carry the load
  (`mechanical_design`).
- **Every bolt has its hole.** A modelled fastener is never a fastener on its own: each
  screw, standoff, insert or dowel passes through a **clearance hole** (with a head/nut
  recess) in the part it crosses and holds in a **threaded/pilot hole or insert seat** in
  the part it takes, both on the same measured pitch. A bolt pattern without holes, or a
  bolt standing on a face or in the air, is a defect fixed in the geometry
  (`mechanical_design`).
- **A connection is proven on both objects.** The holes are enumerated on **each** of the two
  joined parts, matched one-to-one and checked for **coaxiality with the parts assembled**;
  holes on one side only, a different count or pitch, or axes that miss each other is not a
  mounting (`mechanical_design`).
- **A joint sits in the contact zone of its pair.** Its `Origin` (centre and local Z) lies on
  the interface the two links really share — never in the air between separated links and
  never buried inside one body (`joints`).
- **The parent joint first, the link body second.** The link position is the cumulative product
  of every parent joint `Origin` and its own `MountedPlacement`, so a joint is set into its
  position and orientation **before** the link body is oriented around it; a joint corrected
  later drags its whole subtree (`robot_design`, `positioning`).
- **A sensor's parent joint sits on the lens or the scanning organ.** The joint of a sensor link
  is the point the sensor looks FROM, so its centre is exactly on the camera **lens** or the
  lidar **scanning organ**, never on the housing, bracket or pedestal top (`sensors`).
- **A component's own screws are not its mounting.** A ready-made component is fastened to
  its neighbour only through its **external** fastenings — the empty plain or threaded holes
  on its housing, feet, ears or external brackets that take your screw; a hole already
  filled by one of the product's screws (head visible) is an **internal** fastening holding
  the product together and is never a seat (`mechanical_design`, `step_parts` §2).
- **Actuators and force transmission.** Every **active** link is driven by a real
  actuator chosen for its task (above) and quoted from the catalog part — envelope,
  shaft/bore, bolt pattern, mounting face, cable exit. Torque/force must physically
  **reach** the link through shafts, gears, belts, pulleys, couplings, lead screws and
  bearings. The actuator sits **inside the body** that carries it, behind the service
  opening: the **rotor** attaches to the driven link, the **stator** to the parent
  through its mounting holes.
- **Seated is not fastened.** The actuator body is bolted to its neighbour: its own
  fastening holes get **response holes** in the carrying link, one per hole, on the
  measured pitch and **coaxial in the assembled position**, with a free bolt path and a
  reachable head; a seat with no matching holes, an actuator with no usable hole held by
  nothing, or a clamp that was never designed are all defects of the geometry
  (`mechanical_design`).
- **A holder is joined to the body it serves.** Every boss, standoff, insert seat, clip, cradle,
  strap, nut plate or bracket that carries a fastener — and every lid seat, deck standoff, board
  boss or cover clip — is **connected to the body it supports**: grown out of its wall, floor, rib
  or deck, or its own separate body bolted to it, with material continuous over the whole load
  path. A holder floating in the air, touching at a point or an edge, or separated by a gap
  carries no load and cannot hold its part — the screw pulls it away instead of clamping. Proven
  with `check_overlap` against its body plus a `get_snapshot` of the holder in place; a floating
  holder is a defect fixed with `modify_object` (`mechanical_design`).
- **A fastener-holder post near a housing wall is made flush against it.** A boss, standoff or post
  carrying a fastener that stands within **1 cm** of a wall of the housing is grown **flush against
  that wall** over its whole height, so the post and the wall are one continuous piece of material
  and the post acts as a **stiffening rib of the wall** — bracing it against bending and vibration
  and carrying the fastener load into it, instead of loading a thin wall through a small footprint.
  The gap is measured with `measure_geometry` (`min_distance`) and the union proven with
  `check_overlap` plus a `get_snapshot`; a post left 1–10 mm off the wall is a defect
  (`mechanical_design`).
- **Functional body split, standard holes.** A link is one functional body; only a lid, a
  transmission element, a bolted mount / bracket / pedestal, a fastener, a purchased part
  and an electronics board are separate objects. Every mount carries holes for **standard
  fasteners** (M2…M8) with clearance, head recess and a matching threaded/pilot/insert hole
  (`mechanical_design`).
- **The housing is disassemblable.** Every enclosing body comes apart into at least **two separate
  parts** (base + lid/cover/hatch) with **coaxial fastening holes**, so the interior is reachable
  with the robot assembled; a closed one-piece shell is a defect (`mechanical_design`).
- **Both adjacent parts of a housing are drilled.** Two parts of one housing — base and lid, deck
  and wall, panel and frame — are joined only when **both** carry the holes of that joint: one per
  fastener, same pitch, **coaxial when assembled**; holes on one side only is a defect
  (`mechanical_design`).
- **An actuator has a seat and is bolted down.** The carrying link gives it a locating seat (face
  with boss, spigot, pocket or cradle) **and** the housing's **response holes**, one per actuator
  hole, on the measured pitch and **coaxial with its own** in the assembled position
  (`mechanical_design`).
- **Anything fastened on is its own body.** An object attached by fastening holes, screws, bolts,
  clamps or any other fastener is always a **separate body**, never united, cut or booleaned into
  the body it is fastened to — the assembly is built from separate bodies, so every fastened part
  can be unscrewed, swapped, ordered and counted on its own (`mechanical_design`).
- **Board seats carry the board's own holes.** Every object holding a board is drilled for that
  board's mounting holes — one hole per board hole, on its pitch, **coaxial** when assembled; a
  component with no hole of its own sits in a fixing seat (pocket, cradle, clamp, strap), never
  loose on a face (`mechanical_design`, `electronics`).
- **Buildable in the physical world.** Every screw head is reachable by a tool at least at one
  stage of the build, and the build order is designed (a smaller block bolted up first, then
  placed in the larger block and fastened); a head buried in a monolithic body is a defect
  (`mechanical_design`).
- **Actuator room and cable routing.** The actuator sits inside the housing with the space
  its **connector and plug** need; every sensor cable entering the main body passes through
  a modelled **technical hole** (grommet seat) in that wall, and the housing reserves a flat
  mounting area with standoffs for the **control boards** the installed actuators and
  sensors require (`mechanical_design`).
- **Measured first, housing second.** A housing is never modelled before its content: import
  and **measure** every component it must hold — boards (outline AND tallest component and
  connector heights), battery, drivers, converters, IMU, connector bodies — plan the X/Y
  layout, the Z stack and the connector faces, and only then model the walls around that plan.
  A shell "made to fit" afterwards is rebuilt from the measured layout (`mechanical_design`).
- **5 mm between electronics, and no two bodies interpenetrating.** Neighbouring electronic
  components keep at least **5 mm** measured on the real bodies, connectors and plugs included
  (`measure_geometry`, `min_distance`); every neighbour pair is proven with `check_overlap`
  plus a `get_snapshot` showing **both** bodies. On an intersection only the objects that are
  **not** ready-made components are corrected — fit their geometry to the measured part or
  enlarge their internal space — and a purchased part is never trimmed or moved to hide the
  interference (`mechanical_design`).
- **Layers come apart.** If the components do not fit side by side, the box gets decks,
  shelves or carrier plates, each its **own** `PartDesign::Body` / `Part::Feature` inside the
  link's `Std_Part`, each held by standard screws into the level below with the heads
  reachable, so the stack is dismantled with the lid opened and every deck printed on its own;
  one fused solid or a screwless deck is a defect (`mechanical_design`).
- **Electronics inside, camera covered and seeing through.** Every control board — a driver per
  actuator bus, the host / SBC, the IMU and the power distribution board — is a real catalog part
  mounted **inside** a housing on standoffs, never bare on the outside of a link; a camera is a
  ready-made **module** enclosed in a protective cover (the main body or its own block) whose wall
  opposite the lens carries a real lens opening **or a transparent lid/window**, centred on the
  measured optical axis and coaxial with the lens, with no opaque object in front of it
  (`electronics`, `sensors`).
- **Fastening holes at both ends, proven on the axis.** A ready-made component is fastened through
  its OWN free holes — the ones without a bolt head in them — never through a new hole drilled
  into it and never through an internal screw; a modelled link, bracket, pedestal, seat or lid
  carries its OWN clearance/thread holes at every joint. Both are proven with a `get_snapshot`
  **along the bolt axis**, and a joint with no hole on the modelled side is a defect fixed in the
  geometry (`mechanical_design`).
- **Every fastener in the `fasteners` folder, as its own object.** Screws, nuts, washers,
  standoffs, inserts, dowels and clamp screws are collected in ONE top-level `App::Group` named
  exactly **`fasteners`** — never loose in the document root, never buried in a link's body —
  and `set_robot_visible` keeps that folder visible with the robot. A fastener is **never added
  to a `Cross::Link`**: not in its `Group`, not as its Real / Visual / Collision element, not
  through `create_link` / `create_links_filled`, and never fused or cut into a link's body — it
  is a separate purchasable item that only sits in the hole of the part it holds
  (`mechanical_design`).
- **Wheels never touch each other and the axles sit low.** On a wheeled robot no tire may
  intersect another tire, the hull or a fender: the wheel set is proven with a `top` plus an
  `isometric` snapshot with **ALL** wheels installed, and the wheels of **one side** are
  checked **pair by pair** with `check_overlap` — a shared axle, a tandem pair or a close bogie
  is where the interference hides. The **axles sit in the lower part of the chassis**, so most
  of the radius stays below the body as ground clearance; axle height against wheel radius is
  measured with `measure_geometry` and read on `top`/`side` snapshots. An intersection or a
  high axle is fixed in the geometry with `modify_object` (`mechanical_design`).
- **A hub / direct-drive motor is the wheel — inspect the actuator before modelling one.** Before
  a wheel is sketched, the chosen actuator is looked at with `get_snapshot` (`isometric`, `front`,
  `side`) and measured: a **hub, in-wheel or direct-drive motor** already carries the rim, the
  tyre and the **tread pattern**, so the motor IS the wheel and no separate wheel is modelled —
  a wheel on top of it doubles the mass and hides the real tread. Only a bare servo / gearmotor
  gets a modelled wheel around its measured shaft (`mechanical_design`).
- **A fastener holder is joined to the body it serves.** Every boss, standoff, insert seat, clip,
  cradle, strap, nut plate or bracket that carries a screw, nut, insert or dowel — and every lid
  seat, deck standoff, board boss or cover clip — is **connected to the body it supports**: grown
  out of its wall, floor, rib or deck, or its own separate body bolted to it, with material
  continuous over the whole load path. A holder floating in the air, touching at a point or an
  edge, or separated by a gap carries no load and cannot hold its part — the screw pulls it away
  instead of clamping. Proven with `check_overlap` against its body plus a `get_snapshot` of the
  holder in place; a floating holder is a defect fixed with `modify_object` (`mechanical_design`).
- **Holes and cavities carry the transmission.** Every bore, slot, pocket and cavity
  that receives an actuator or transmission element gets the measured diameter, depth
  and offset and is **checked twice** — a targeted snapshot with `measure_geometry`
  plus one general snapshot looking INTO the cavity. An element that cannot be
  inserted means the **part** is wrong (`inspection`).
- **The body must be what was ordered.** A modelled part can come back without its
  holes, actuator cavities, bolt pattern, ribs or lid and still recompute cleanly:
  the description you wrote in the script is the acceptance list (count, diameter,
  depth, offset, visible in a snapshot), a housing needs a service opening closed by
  a lid, and ribs/gussets carry a root radius. Checklist: `inspection`.
- **No overlap with the parent link.** No part of a movable link may penetrate its
  parent over the whole joint range — `check_overlap` is a hard gate. On a wheeled robot
  **no wheel may touch another wheel, the hull or a fender**: with all wheels installed a
  `top` snapshot proves the wheel set and `check_overlap` proves the wheels of **one side**
  pair by pair, since a shared axle, a tandem pair or a close bogie is where the
  interference hides (`mechanical_design`).
- **Functional dimensions.** Size matches purpose: wheels **below** the chassis, a
  lens **outside** the body, a free lidar scan plane, a foot on the ground, gripper
  reach. On a wheeled robot the **axles sit in the lower part of the hull**, so the greater
  part of the radius stays below the body as ground clearance — axle height against wheel
  radius is measured with `measure_geometry` and read on `top` and `side` snapshots
  (`mechanical_design`). A **lidar sits on a modelled pedestal that is built BEFORE the
  lidar link** and lifts its scan plane above every neighbour, because the parent joint of
  that link — not
  the sensor body — is the origin of the field of view; the lidar link is a separate link
  on top of the pedestal, and that parent joint is photographed with a targeted
  `get_snapshot` after the installation and after every correction (`sensors`).
- **Weight-optimised mechanics.** A link is a **part**, not a primitive: material only
  where it carries load (ribs, pockets, lightening holes, thin webs) plus every
  functional detail (tyre **tread**, gripper pad **texture**, bosses, clearance bolt
  holes, bearing seats, chamfers, fillets).

A link next to a **ready-made part** takes its interfaces — bore/shaft, bolt spacing,
flange pattern, actuator envelope, cable exit — from the measured part and
reproduces them as its **mounting seats** (`step_parts`). Where neither the library
nor the parts at hand satisfy these rules, rework the link with `modify_object`.
Never fake an interface with a flat face, never accept a robot that cannot stand on
its wheels, has no actuator behind a movable link or is made of primitives.

Subelement references are Name-based and must be **complete**:
`<real_link>.<inner_link_name>.<feature>.<subelement>`, e.g.
`real_l_chassis001_.chassis001.Box.Face3`, built from the `Reference.prefix` of
`get_objects_info([link])` plus `.FaceN`/`.VertexN`/`.EdgeN`. Take the names from
`Geometry` exactly as reported: faces come in `Geometry.faces` and each face lists
its own `vertices` (there is no separate vertex list), under the name **the object
itself uses** (`Vertex60`, not `Vertex2`), so it is usable unchanged. A link
renumbers the sub-elements of the shape it links, so a shortened path addresses a
**different** face of the same part:

```
correct:  real_l_ST_3235M_20211119_A_ASM001_.ST_3235M_20211119_A_ASM002.Part__Feature012.Face14
wrong:    real_l_ST_3235M_20211119_A_ASM001_.Face14      (another face!)
```

A robot link (`l_...`) is never a reference. Confirm the element with
`measure_geometry` (`center`, `surface_type`, `radius`) before using it.

### Verify with snapshots

Every object that `create_object` or `modify_object` produced is checked **in the very
next call**, before anything is built on it: `get_snapshot` of each label from
`created` (and of the target of a `modify_object`) from `front`, `top` and `left`.
Those three views expose a missing hole, a split cavity, a forgotten rib or a body
built without its lid — a defect the result JSON never reports. The same three views
are repeated after each `modify_object` fix, so the A.4 loop accepts a link only once
they are clean.

No link and no installation is accepted on a tool result alone either: **look at it** —
`get_snapshot` from at least `isometric`, `top`, `front` and one `side`, both sides
for a symmetrically installed part, plus a targeted sub-element view of every seat
and joint axis. **Visual proof is the only proof against a modelling mistake**: the
script can drop a hole, split a cavity, forget a rib or return a part without its
lid, and a clean `doc_recompute()` says nothing about it. The acceptance rules —
subelement paths, seat coaxiality, the two pictures of a hole, the
description-versus-body comparison, sketches outside the body, a hidden `Tip` — are
the `inspection` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

A **wheeled robot** has one more picture nobody may skip: with **all** wheels installed, the
chassis is photographed from `top` and one `isometric`, and that wheel set must show no tire
cutting into another tire, the hull or a fender — then the wheels of **one side** are checked
**pair by pair** with `check_overlap`, because a shared axle, a tandem pair or a close bogie
hides the interference behind a parallel-looking layout. The `top` and `side` views also prove
the **axle height**: the axles belong in the lower part of the chassis, so the greater part of
the radius stays below the hull as ground clearance. An intersection or a high axle is fixed in
the wheelbase, wheel width, radius or hull side with `modify_object` — never by nudging a link
(`mechanical_design`).

A snapshot always shows a **finished, visible part**, so a picture is proof of the
geometry and never of a display accident. For the capture the tool makes visible the
`Tip` of every body the target draws through (a body draws only through its `Tip`; a
link without it falls back to the **first** feature, the "half-built chassis" look),
the target's whole ownership chain (the `real_...` element, inner links, imported part
tree and every owning container — a hidden `App::Part`/`App::Link` draws no child,
even in the source part of a path like `real_l_RS001_.RS002.RS02.Face1`), and it
restores the previous state afterwards, also on failure. Never shown: intermediate
features, the expanded source, origin planes/axes/points. A robot link is fitted by
its `real_...` scene node, not by the `Cross::Link` box that spans the whole tree.

For a sub-element capture `gap_mm` is also the **zoom** (view height = `gap_mm / 30`):
`30` is the tight close-up, the default `100` shows the feature with room around it,
`500` is the widest frame for finding it in an assembly; the range is clamped to
30…500. An object capture has no stand-off and ignores it — exclude or isolate the
neighbours instead of zooming an object.

The green highlight belongs to `highlight_object` alone, never to `subelement`: with
`highlight_object: false` a sub-element close-up photographs the feature in its own
colour, and only with `highlight_object: true` is the bright, half-transparent green
overlay painted on it.

### The build loop

The source of truth is the `general_algorithm` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py): write
it as a TODO list and work through it in order. Read the topics in this order:
**`approach_to_work` first** (where the parts come from and the hard gates),
`general_algorithm` second, the per-step topics next (`step_parts` and `actuators`,
`electronics` for the boards and the camera module, then `mechanical_design` for the
mountings that join the parts, `create_robot` and `robot_design` for the link tree and
its placements), `tools_descriptions` as the
per-tool reference and `best_practices` last as the checklist. Every rule is stated
ONCE, in the topic named after the build step it belongs to, and the other topics
only reference it — so a step topic is read when that step is worked, not before.

Outline: **Step 0** plan the links (each with its neighbour interface, joint
mechanism, **actuator chosen for its task with its numbers**, placement reference,
mirroring risk, functional dimension and snapshot set; for a box that holds boards, a
battery or other internals also the **measured component layout with its X/Y/Z, its
5 mm clearances and its layers** — every part measured before the walls are planned — the
**removable lid on standard screws** with its land, its opening sized from the content, and
the **harness objects with their spatial names and function colours** in one `WiringHarnesses`
folder, never as robot links); **Phase 0** create the
single project document; **Phase A** bring in the ready-made parts, announce where
the parts come from and build each missing link with `create_object` one at a time,
snapshotting its objects from `front`, `top` and `left` immediately after each call;
**Phase A2** design and add the electronics and the actuators from the available
electronic components and actuators (`electronics`), then **measure** every ready
component and design the housing around that measured layout with its seats and
fastenings of the required dimensions (`mechanical_design`) — **nothing is positioned
at this stage**; only when the components and the mechanical objects exist does the
robot design and the positioning of the parts in space begin (`robot_design`);
**Phase B** run the main algorithm — the electronics are laid out and proven with
`check_overlap` before their housing is closed, housings get their lid, every board link is
marked `MaterialNotCalculate = True`, the harness plugs into the real connectors, every
fastener lands in the top-level `fasteners` group and every unused object in the top-level
`tmp` group, and `calculate_mass_and_inertia` runs **after** that exclusion; then, in one
`create_object` call after the clean `doc_recompute()`, the two `Spreadsheet` objects are
created and filled (`BOM_Master` and `Power_Budget`), before the robot is shown and before
the report.
Keep the plan and the per-link state in context and do not compress it on context
compaction.

### Reporting after every call

The chat is the running log of the build, not only the final answer. After
**every** tool call post one short note built from what the tool returned or did:

- the object and label it created, the value it measured, the placement it made,
  and the verdict fields read first (`success`, `status`, `overlap`, `kept`,
  `not_found`, `warnings`);
- an error in the result, quoted, together with what will be fixed or retried —
  a failure is never swallowed and never silently retried;
- one such note for every important intermediate stage as well: the part
  provenance announced, the plan accepted, a part found and accepted, a link
  positioned, a gate passed or failed, an original hidden again.

The finished robot closes with the mandatory **final-report tables**, always with units.
They are **`Spreadsheet` objects in the document first**, created and filled with
`create_object` right after `calculate_mass_and_inertia` and a clean `doc_recompute()`; the
chat prints only their condensed digest (see "The tables are `Spreadsheet` objects"):

- **Power budget** — one row per consumer (every actuator, board, sensor, receiver and
  regulator) with its `V`, `A` and `W`, followed by three summary rows in this order, labelled
  in English with the industry terms: **`Total Power Consumption`** (total consumption, `W` and
  the `A` drawn from the pack), **`Total Battery Capacity`** (total battery supply, usable `Wh`
  and the continuous `A` it can deliver), and the **`Estimated Runtime`** (usable `Wh` ÷ total
  `W`) written as **whole HOURS plus the REMAINDER in MINUTES** — the format `H h MM min`
  (`3 h 25 min`, `0 h 45 min`), never a decimal fraction of an hour and never minutes alone —
  checked against at least **3 h** for a wheeled robot and **30 min** for a multicopter.
- **Bill of materials — the `BOM_Master` sheet, 10 columns A–J** — `#`, `Category`, `Name`,
  `Model / Variant`, `SKU / Part Number`, `Manufacturer`, `Qty`, `Price / unit`, `Price / lot`,
  `Notes`, one row per **unique** component (identical parts merged, quantities summed for the whole
  assembly), grouped by one of exactly seven categories (`ELEC_MOD`, `SENSOR`, `ACTUATOR`, `POWER`,
  `FASTENER`, `CABLE`, `MECH`) with a `══ <CATEGORY> ══` separator row between groups, numbered
  continuously, and a `TOTAL QTY` row at the end. `Price / unit` is the price of ONE piece and
  `Price / lot` the price of the whole quantity of that row (`Qty` × `Price / unit`), both in USD;
  the last row of the `Price / lot` column is the **grand total** (`=sum` over that column). Prices
  are **approximate** — a `NOTE` row under the table says so (with the currency and the date of the
  estimate) and **no `~` stands next to a price**. `Notes` carries the constraint that matters (rail
  and voltage, interface, I²C address conflict, temperature limit, torque) and the **endpoint(s) it
  connects** with the **interface** it uses (signal/protocol, connector family and pin count,
  `V`/`A`) — the BOM doubles as the wiring map.

- **Electronics summary** — one short line per electronic component with its **purpose in THIS
  system** (what it does in the built robot, not the catalog blurb): the `V` rail it makes, the
  motor set it drives, the quantity it measures, the link it carries, the device it talks to.
  Add no new columns and no datasheet text — one line, one component.
- **Excluded from mass/inertia** — the printed circuit boards, **named**, together with the
  reason: their link carries `MaterialNotCalculate = True` because a board has many nested
  bodies and the calculation can run far too long. Never report a mass or inertia figure for an
  excluded board, and never hide the exclusion; the same list is a `NOTE` row under the
  `TOTAL QTY` row of `BOM_Master`.

The report also confirms in one line that every required actuator and battery is present and
mounted, that the board set covers voltage conversion, control, sensing and communication, and
that every connected pair has a decided interface and a cable or adapter behind it.

**The chat digest of `BOM_Master` is CONDENSED**: at most **50 data rows**, and in them only
`#`, `Category`, `Name`, `Model / Variant` and `Qty` — `Notes`, `Manufacturer`,
`SKU / Part Number` and both `Price` columns are **dropped from the chat**, which states in one
line that the full table (all ten columns, every row, the total) is the `BOM_Master` Spreadsheet in
the document. Over 50 real components, print the first 50 and «… ещё N строк — в `BOM_Master`».
The sheet is the authority; the chat is its summary, never a second table.

The rule is stated in the `general_algorithm` topic (REPORTING block) and is
part of the `best_practices` checklist.

### The tables are `Spreadsheet` objects

A table that exists only in the chat is not a deliverable: the robot's finished document
carries its own BOM and power budget. Create them with ONE `create_object` call, after
`calculate_mass_and_inertia` and the clean `doc_recompute()` — a BOM filled from figures older
than the mass run is a defect.

```python
bom = doc.addObject('Spreadsheet::Sheet', 'BOM_Master')
bom.Label = 'BOM_Master'
bom.set('A1', '#')            # set() takes TWO STRINGS: an int raises
bom.set('B1', 'Category')     #   set() argument 2 must be str, not int  -> use str(qty)
bom.set('G7', str(qty))
bom.set('G30', '=sum(G2:G29)')  # a formula is a string starting with '='
bom.setStyle('A1:J1', 'bold')   # styles and colours take RANGE strings
bom.setBackground('A1:J1', (0.85, 0.89, 0.94))
bom.mergeCells('B3:J3')         # the ══ CATEGORY ══ separator row
bom.setColumnWidth('A', 10)      # EVERY column: TWICE the default width
bom.exportFile('/tmp/BOM_Master.tsv')  # exportFile writes TAB-separated text
```

- **`set()` is string-only** and a numeric-looking string is stored as a **number** — write an
  SKU like `065` deliberately as text, and read cells back with `getContents(cell)` (raw text,
  `'…` for text cells, `=…` for formulas) or `get(cell)` (evaluated value);
- **formulas** are strings starting with `=`, so `get('G30')` proves the `TOTAL QTY` row
  really sums the column;
- **`setStyle` / `setBackground` / `mergeCells`** accept range strings — bold the header, tint
  the category rows, merge `B:J` of each separator row;
- **`setColumnWidth`** — set EVERY column to **twice** the default width, so the cells are readable;
- **`exportFile` writes tab-separated text**, not comma-separated: export `.tsv`, or accept
  the tabs in a `.csv`; then confirm the file exists, is non-empty and holds as many rows as
  `sheet.getUsedRange()`;
- a sheet created and left empty, or a table written only in the chat, is an incomplete
  report — the digest and the sheet must show the same finished robot.

Also available on the sheet: `getUsedRange`, `getNonEmptyCells`, `setAlias`/`getAlias`,
`insertRows`/`removeRows`, `setForeground`, `setAlignment`, `clear`/`clearAll`, `importFile`.
The full specification of the columns, the categories and the fill rules is in the
`general_algorithm` topic (FINAL REPORT block).

## Tools

Each row is a **one-sentence summary**; the arguments, result fields and pitfalls are in the
**`tools_descriptions`** topic of `instructions_to_work_with_tools`.

### Documents

| Tool | Summary |
|---|---|
| `list_documents()` | Open documents; `active` names the active one. |
| `create_document(name)` | Create a document and make it active. |
| `set_active_document(name)` | Make a document active for every other tool. |
| `move_objects_to_document(object_labels, document, source_document='')` | Move objects and children into another document, repairing broken parts. |
| `close_document(name, discard_changes=False)` | Close a temporary document, deleting its content. |

### Creation

| Tool | Summary |
|---|---|
| `create_robot(name)` | Create an empty `Cross::Robot` container. |
| `create_link(robot, name, add_to_robot)` | Create a `Cross::Link`, optionally added to a robot. |
| `create_links_filled(robot, object_labels)` | Links with Real/Visual from existing objects; sources get hidden into `robot_parts_origins` and must stay hidden; a composite `Part` gives ONE link. |
| `create_joint(robot, name, parent_link, child_link, type, lower, upper, effort, velocity)` | Joint between two links with type and limits; it belongs in their contact zone. |
| `create_joints_filled(robot, link_labels_in_order, connect_type)` | Joints over links: `chain` consecutive, `spider` all to the hub; each in its pair's contact zone. |

### Joints, materials, inertia

| Tool | Summary |
|---|---|
| `set_joint_values(robot, values)` | Degrees for revolute, millimetres for prismatic joints. |
| `set_material(object_names, material_card_path, density, card_name)` | Set the material or only the density; links inherit the robot material. |
| `calculate_mass_and_inertia(robot_or_link_labels)` | Mass, inertia and center of mass; needs material and shape. |

A joint rotates around its **local Z** (revolute/continuous) or translates along it
(prismatic); orient that Z by rotating the **joint**, never the link — the link is
rotated only to correct its **own body** (see "Correcting the body of a link
separately from its joint"). Every movable joint carries an **actuator** chosen for
its task, mounted on measured seats with the force reaching the link: the `actuators`
topic. Mass and inertia are read from real material and shape, and the actuator demand
is computed from them: the `materials` topic. A **printed circuit board link is excluded**
from that calculation: set `MaterialNotCalculate = True` on the board's `Cross::Link` with
`modify_object` (a board carries hundreds of nested bodies — pins, pads, chips, headers,
vias — so the calculation can run far too long), then name the excluded boards in the final
report (`general_algorithm`).

A joint belongs in the **contact zone** of the two links it joins — its `Origin` on the
interface they really share, never in the air between separated links and never buried in one
body (see "Robot design"); both links carry the mounting holes of that seat, checked there
(`mechanical_design`).

### Positioning and measurement

| Tool | Summary |
|---|---|
| `set_placement_between(target, ref1, ref2, move)` | Join the child reference onto the parent reference by centers. |
| `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` | Connect a sensor link to its parent and aim it along local X. |
| `set_placement_vision_mode(robot)` | Show only Real elements, hide Visual and Collision. |
| `set_robot_visible(robot, hide_other_objects)` | Show the whole robot's element chains; `hide_other_objects` (default `true`) hides the other **top-level** objects, not their trees — the `WiringHarnesses` and `fasteners` folders and the objects in them stay visible, `tmp` is hidden. |
| `rotate_object(object_name, axis, angle_deg)` | Rotate a joint `Origin`, link `MountedPlacement` or LCS. |
| `measure_geometry(ref1, ref2, mode)` | Exact distance between subelements, or a radius; output in mm. |
| `check_overlap(parent, child)` | Test whether two objects overlap; touching is not an overlap. |

**Overlap check** is mandatory per child, after its joint is oriented and before
collisions/materials; on failure mirror the child and re-check. **Sides** are as seen
from BEHIND the object, looking forward. Every installation is verified with snapshots
(`inspection` topic). The body-versus-joint correction is the section above.

### Collisions

| Tool | Summary |
|---|---|
| `create_collisions(link_or_robot, type)` | Collision shapes for several links/robots; default `copy` geometry. |

One call without `type` for the whole robot; the `collisions` topic has the rest.

### Controllers and broadcasters (ros2_control)

Choose them from the robot's **purpose** and its **actuated joints** — the full
selection rules and the metre conversion are in the `controllers` topic:

- Actuated joints → `joint_state_broadcaster` (`kind='broadcaster'`).
- Chassis → a drive controller for its wheels; manipulator →
  `joint_trajectory_controller`; gripper → `gripper_action_controller`.

| Tool | Summary |
|---|---|
| `list_controller_types()` | Available controllers and broadcasters to add. |
| `create_controller(robot, type, name, kind)` | Add a controller or broadcaster to a robot. |
| `get_robot_controllers(robot)` | Controllers and broadcasters present on a robot. |
| `list_controller_parameters(controller)` | Configurable parameters of a controller. |
| `set_controller_parameter(controller, parameter, value)` | Set one parameter; distances are in metres. |
| `set_controller_parameters(controller, values)` | Set several parameters at once. |

### Sensors

A `Cross::Sensor` is hosted by a `Cross::Link` **or** a `Cross::Joint` only, has no
position of its own and needs its **own dedicated link** to be aimed independently.
The selection, frame check and installation rules are in the `sensors` topic; the
placement tool is listed under "Positioning and measurement" above.

**A sensor link always gets its sensor.** A link created to host a sensor is finished only
with `create_sensor` of the matching type on it — a sensor link with no sensor is unfinished.
The **parent joint of that link is the sensor's orientation and the point it looks from**, so it
is placed and aimed accordingly; camera and lidar are handled differently (`sensors`).

**Sensors must never block each other's view.** No sensor may look at the back of
another one: place it **above, below, to the left or to the right** of the other
sensor so the fields of view do not intersect — never back-to-back, never in the
shadow of a neighbouring sensor. A **circular sensor such as a lidar** needs free
space in **every** direction: mount it at the highest point with nothing around its
scan plane. Prove it with one snapshot per sensor plus a `top` and two opposite
`side` views of a lidar; if the view is blocked, reposition the sensor (or rework
the body with `modify_object`) — a negative `check_overlap` is not proof that the
view is clear.

**A camera's sensor box sees through to the lens.** When a camera sits inside a box or housing
(a camera block, a sensor box or the main hull), the wall **opposite the lens** is not blind: it
carries either a real **opening** centred on the measured optical axis, or a **transparent lid /
window** of that outline (its own body, held like any lid). No **opaque** object — wall, rib,
bracket, opaque lid, cable or mast — may cover the lens or cross its field of view. Prove it with
a `get_snapshot` taken **along the optical axis** from outside toward the lens: the lens is
visible, concentric with the opening or window, the window is transparent, and nothing opaque
stands between the camera and its target. A closed opaque cover, a lid that hides the lens or a
bracket over it is a defect fixed in the geometry with `modify_object`, never hidden by moving the
camera (see "Mechanical design").

**A lidar stands on a pedestal, and the lidar link comes AFTER the pedestal.** The field of
view of a sensor link leaves from the **parent joint of that link**, so that joint — not the
sensor body — is the origin of the scan zone: mounting a lidar flush on a flat face buries
the origin inside the hull, the frame, the raised edge or the wheel tops, and the 360° view
is cut in every direction. The mount is therefore a real **pedestal**: its own body — a
column, mast or boss with a mounting flange, bolt holes into the parent, ribs or a draft
angle (see "Mechanical design") — bolted to the parent (or one separate part of it) that
lifts the **scan plane above every neighbour**. Design its height from `measure_geometry`
(the joint centre against the top faces of the neighbours). **The lidar link itself is built
on top of that pedestal**: the dedicated sensor link sits ON the pedestal top, its parent
joint at the scan plane height, its base screwed into the pedestal's modelled holes, and its
cable fed down through the pedestal's cable hole into the housing. A lidar lying directly on
the body top, a lidar at the same height as a neighbouring part, or a "pedestal" that is
really the sensor link's own body is a defect of the sensor mount and is reworked with
`modify_object`, never faked by raising the placement.

**The parent joint sits strictly at the lens or the scanning organ.** The parent joint of a sensor
link is the point the sensor looks FROM, so its centre belongs exactly on the **lens** of a camera
or on the **scanning organ** of a lidar (the dome / rotating head), never on the housing, the
bracket or the pedestal top. A joint offset from the lens shifts the whole field of view and every
projection of a measurement, so the joint is placed on the measured lens centre and only then is
the sensor body oriented around it (`robot_design`).

**The parent joint is always photographed.** The frame the sensor looks through is never
accepted from reasoning or from the placement result: after the sensor link is installed AND
after **every** correction — of the parent joint or of the link body — take a **targeted
snapshot of the parent joint** of the sensor link
(`get_snapshot(object_name='<parent joint>', isolate_object=True)`) and read its labelled
`X`/`Y`/`Z` axes against +X forward (look), +Y LEFT seen from behind, +Z up; then re-check the
view (`front`/`side` from the look direction, `top` plus two opposite `side` views for a 360°
lidar). A joint shown only once, or a body corrected without a following joint snapshot,
leaves a sideways or upside-down sensor — the joint snapshot is the proof.

| Tool | Summary |
|---|---|
| `list_sensor_types()` | Available sensors, grouped by attachment element. |
| `create_sensor(element, type, name)` | Add a sensor to a link or joint; a link sensor needs its own link. |

### Scene and snapshot

| Tool | Summary |
|---|---|
| `list_scene_objects()` | JSON description of the scene. |
| `get_objects_info(object_labels)` | Details of several objects: groups, references, face geometry. |
| `get_objects_info_via_api(code)` | Run FreeCAD Python that only **reads** objects; returns its printed console output and keeps no change. Keep the code cheap — it runs synchronously in the GUI thread, so heavy loops freeze FreeCAD. |
| `change_visibility(object_labels, visible, include_tip)` | Show or hide objects and their build-chain `Tip`. |
| `doc_recompute(document)` | Recompute; return console errors and invalid objects to repair. |
| `get_snapshot(object_name, view, subelement, ...)` | Capture the target with its `Tip` visible, never a half-built chain or a link source. |
| `download_step_part_to_doc(query, part_id, name, download, ...)` | Search the step.parts catalog, download one part, import it (a composite `Part` is one link). |
| `create_object(code)` | Run FreeCAD Python that **creates** objects; one transaction, aborts when nothing is added. One body per link, separate bodies only where function demands it (lid, transmission, bolted mount, fastener, purchased part, board), grouped in one `Std_Part`; every part is then checked with `check_overlap`. |
| `modify_object(code)` | Run FreeCAD Python that **changes** existing objects; one transaction, aborts when an object is added. Changed parts of a composite link are re-checked with `check_overlap`. |
| `delete_objects(names)` | Delete objects in one transaction, cascading to owned content. |

#### `create_object` / `modify_object` / `get_objects_info_via_api`: direct code

`get_objects_info_via_api` is the read-only sibling of the two modelling tools: it takes the
same `code`, runs it in the active document, and returns `{success, status: "read", document,
object_count, console_output, message}`. Use it to interrogate the API (`App.ActiveDocument`,
`obj.Shape.Faces`, `Part.Shape.exportStep`, ...) when `get_objects_info`/`measure_geometry` do
not expose the fact you need: everything the script prints lands in `console_output`. The call
runs inside its own transaction: it is **committed** when the script changed nothing, leaving the
document exactly as it was, and **aborted** when it created, edited or deleted objects, so nothing
is ever kept — `discarded`/`edited`/`removed` list the created, modified and deleted objects and
`warning` confirms the rollback, while only the printed output survives. An exception returns
`{success: false, error, traceback, console_output}`. Keep the snippet light: it runs
synchronously in the GUI thread, so computationally heavy code (large loops, full-shape scans)
freezes FreeCAD until it finishes.

The code is checked for **forbidden fragments** before it runs. `.isInside`, `.common(` and
`.distToShape(` are rejected outright: the call returns `{success: false, error,
forbidden_fragment, recommendation}` and nothing is executed. The `error` names the offending
fragment and the `recommendation` says how to rewrite it (a direct comparison against the
`obj.Shape.BoundBox` coordinates — `bb.XMin`/`bb.XMax`, `bb.YMin`/`bb.YMax`, `bb.ZMin`/`bb.ZMax` —
for a point test or an envelope test). `.distToShape` is on the list because it compares every face
pair, so its cost grows with the product of the face counts and it freezes FreeCAD on a detailed
part. Rewrite the snippet without the fragment and call again.

The two modelling tools take `code`, run it **unchanged** in ONE transaction on the active
document (`doc` is bound to it, `App`/`FreeCAD`, `Gui`/`FreeCADGui`, `Part`, `Sketcher` and
`math` are in scope) and never raise: the outcome is always a JSON object.

- Success: `{success: true, status: "executed", action, document, transaction,
  object_count, created, tips_made_visible, message, console_output}`. Read
  `created` / `message` to confirm what happened, then — **in the very next call**,
  before anything is built on top of them — take `get_snapshot` of every label in
  `created` from `front`, `top` and `left`. A `modify_object` is verified the same way
  on its target, and the three views are repeated after every fix.
- Failure: `{success: false, error, traceback, console_output}` and the transaction is
  **rolled back** — read `error`/`traceback`, fix the script and call again, then
  `doc_recompute()`.

They are NOT interchangeable: `create_object` aborts when the code adds no object,
`modify_object` aborts when it adds one, so a wrongly-scoped call leaves the document
untouched. Build the geometry with the dedicated tools when one exists; use these only
for what no dedicated tool covers.

**Split a link only where function demands it.** A robot link is ONE functional body, not
a set of solids carved up for detail. A separate physical object — its own
`PartDesign::Body` (or `Part::Feature`), one member of the link's `Std_Part` — is built
ONLY where the part must really be separate: a **lid, cover or service hatch**, a
**transmission element** (gear, pulley, belt, chain, lead screw and nut, coupling, shaft),
a **bolted mount, bracket or pedestal**, a **fastener**, a **purchased component** and an
**electronics board**. Bosses, ribs, pockets, walls, holes, chamfers and every other
detail belong to the body of their link. Collect the separate objects in ONE `Std_Part`
(`App::Part`) container; that container is what becomes the robot link. Never fuse an
actually multi-part link into a single solid either: fusing throws away the parts'
identities, their separate materials and their individual masses.

The body also has to be serviceable and wired: free space at the actuator connector for
its plug, a **technical hole** for every sensor cable entering the body, holes for
**standard fasteners** (M2…M8) in every mount, and a flat area with standoffs and screw
holes for the **control boards** chosen from the installed actuators and sensors (see
"Mechanical design").

The three-view check (`front`, `top`, `left`) is the acceptance gate of a modelling
call, not a final review: it catches a dropped hole, a split cavity, a missing rib or a
body returned without its lid while the defect is still one `modify_object` away. The
full set — `isometric` plus both sides plus the targeted sub-element views — belongs to
the installation check later ("Verify with snapshots").

**A composite link is also checked on the mechanics, not only on the pictures.** For
**every** part of the `Std_Part` — each object in its `Group`, the container itself
included — call `check_overlap(nearby body, part)` against the nearby bodies: the
**parent** link, the neighbouring links, the fasteners and the actuator that shares the
seat. `overlap: false` is the wanted result; bodies that merely **touch** their seat are
correct. `overlap: true` is a **defect of that part's seating place** in your model, so the
part goes **back for rework** — a `modify_object` that corrects the seat (a bore, pocket,
boss, recess or relief that was planned too small or at the wrong offset, a profile that
runs into the neighbour), quoting the measured numbers. Never shrink or chamfer the part
to fit, never shift the link, never re-place it and never accept the `overlap: false` that
follows such a shift: that hides the wrong seat. Repeat the check after every
`modify_object` of that link, before installation, and remember it does not replace the
per-child overlap gate of the installation stage.

#### `isolate_object`: the target alone, or the whole assembly

`isolate_object` (default `true`) hides every unrelated object and restores it after
the capture; the target, the `Tip` its geometry lives in and every container that
**gates** it stay visible. `false` keeps the whole scene **and** makes every
`Cross::Link` draw with the `Tip` behind it — necessary because a link draws through
the `real_...` element links in its `Group`, which are normally hidden, so a
non-isolated capture would otherwise show the target plus whatever happened to be
visible. `hide_objects` is applied after that and still wins.

#### `hide_objects`: hide every drawing copy of a part

`hide_objects` removes names or labels from the picture for the duration of the
capture and restores their visibility afterwards; the capture target and any
`keep_visible_objects` entry can never be hidden. One part can be **drawn twice**, so
naming any of its objects — the `Cross::Link`, its `real_...` element link, an
`App::Link` inside the tree or the raw source — closes every copy: the object's own
drawing and its `Tip`, everything reached through `Group`, and the `LinkedObject` of
every link in the tree (the aliased solid, which is not in the `Group` and is stored
as an `App::PropertyXLink`, a type the generic lookup does not enumerate). Hiding a
`PartDesign::Body` and hiding a `Cross::Link` behave alike: the name identifies the
part, not one visibility flag — use `change_visibility` for a plain toggle.

#### Strict versus lenient addressing: `only_robot_link`

`only_robot_link` is an **addressing** switch, not a framing one: it decides WHICH
geometry a reference may name. It applies to `get_snapshot` (both the `subelement`
path and the `object_name` target); `measure_geometry` and the positioning tools
resolve a reference on the object the caller named.

| Value | Mode | What a reference may name |
|---|---|---|
| `true` | **strict** | Only the **dynamic** `Real` element of a robot link, and the path MUST START at it: `l_wheel001.wheel001.Cylinder.Face2` (rewritten to `real_l_wheel001_`) or `real_l_wheel001_.wheel001.Cylinder.Face2`. Anything else is **refused** with an error naming the object. |
| `false` (default) | **lenient** | **Any** object in its own right — a `Part::Feature`, a body tip, an `App::Part` (its aggregated shape), a source body, an object inside a link tree — captured where that object sits. |

Strict mode refuses a shared source body (four wheels from one `wheel` body, at the
origin, not at the link's placement) and any object **inside** the Real tree named
without its link (the `App::Part` wrapper, a body, a bare `<feature>.FaceN`) — the
path would not say WHICH link is meant, so the error lists the candidate links. A
strict path must also **stay on the link**: no level may be the `LinkedObject` the
link was created from, so `real_l_RS001_.RS002.RS02.Part__Feature.Face1` is refused
(`RS02` is the shared original `App::Part`) while
`real_l_RS001_.RS002.Part__Feature.Face1` is accepted. FreeCAD would happily follow
the hop, and the picture and measurement would then be of the original geometry at
its own placement — which is exactly why the check exists.

Typical uses: `true` — "where is this face **on the assembled robot**", a seat, bore
or bolt pattern that matters mechanically; `false` — "show me this part / this face",
e.g. a source detail shared by several links. Do not use one mode to emulate the
other: the strict mode selects a **different object**, so a path valid in one mode
may legitimately fail in the other — that is the check working, not a bug.

### Agent instructions

| Tool | Summary |
|---|---|
| `instructions_to_work_with_tools(topic)` | Return the agent instructions; `topic='all'` returns every topic. |

### Holes, cavities and seats

The mandatory two-picture rule — a targeted snapshot of the seat plus one general
snapshot looking **INTO** the cavity, and the verdicts that follow — is stated ONCE
in the `inspection` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py), as are
cavity access, lid design, rib fillets and the **description-versus-body**
comparison (a modelled part must contain every hole and actuator cavity that was
ordered).

A **fastener is never modelled without its hole**: every screw, standoff, insert or dowel
needs a clearance hole with a head/nut recess in the part it crosses and a threaded, pilot
or insert hole in the part it takes, both on the measured pitch — the rule is stated in the
`mechanical_design` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

**A holder is joined to the body it serves.** The hole is only half of a fastening: the boss,
standoff, insert seat, clip, cradle, strap, nut plate or bracket that carries the fastener — and
every lid seat, deck standoff, board boss or cover clip — must be **connected to the body it
supports**, grown out of its wall, floor, rib or deck (or its own separate body bolted to it),
with material continuous over the whole load path. A holder floating in the air, touching at a
point or an edge, or separated by a gap carries no load and cannot hold its part — the screw
pulls it away instead of clamping. Proven with `check_overlap` against its body plus a
`get_snapshot` of the holder in place; a floating holder is a defect fixed with `modify_object`
(`mechanical_design`).

**A fastener-holder post near a housing wall is made flush against it.** A boss, standoff or post
carrying a fastener that stands within **1 cm** of a wall of the housing is grown **flush against
that wall** over its whole height, so the post and the wall are one continuous piece of material
and the post acts as a **stiffening rib of the wall** — bracing it against bending and vibration
and carrying the fastener load into it, instead of loading a thin wall through a small footprint.
The gap is measured with `measure_geometry` (`min_distance` between the post and the wall) and the
union proven with `check_overlap` (contact along a face, not an overlap) plus a `get_snapshot` of
the post in place; a post left 1–10 mm off the wall is a defect fixed with `modify_object`
(`mechanical_design`).

**A ready-made part is joined through its OWN free holes; a modelled part carries its own
holes.** The fastening holes of a purchased component that may be quoted as a seat are the ones
**without a bolt head in them** — a free, empty bore that takes YOUR screw; a bore already filled
by a screw head belongs to the product's own internal screws and is never a mounting point. A part
you modelled is not a mounting interface until it carries its own clearance/thread holes at every
joint. Both facts are proven with a `get_snapshot` **along the hole axis**: an empty bore with the
response hole coaxial under it on one side, a real bore through the body and the matching hole in
the neighbour on the other.

**A camera's box sees through to the lens.** A camera sensor box, camera block or hull window
carries, on the wall opposite the lens, a real opening or a transparent lid / window centred on
the measured optical axis, and no opaque object stands between the lens and its target — proven
with a `get_snapshot` taken along the optical axis (`mechanical_design`, `sensors`).

An **actuator is never accepted on its seat alone**: before the carrying link is written, the
external fastening holes of the measured catalog part are recorded one by one (diameter,
`center`, `axis`, depth/thread) and the link reproduces them as **response holes**, coaxial in
the assembled position. The targeted snapshot of the seat must show the actuator's holes over
the link's holes; an actuator with no external fastening hole gets a designed clamp, collar or
bracket. The rule is in the `mechanical_design` and `actuators` topics
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

**Two parts of one housing are drilled on BOTH of them.** A base and its lid, a deck and the wall
it sits on, a panel and its frame, a cover and the body it closes are joined only when **both**
carry the holes of that joint — one per fastener, on the same measured pitch, **coaxial in the
assembled position** (clearance in the crossed part, thread/pilot/insert in the receiving part).
Holes on one part only, a different count or pitch, or axes that miss each other is not a
fastening: a defect fixed in the geometry with `modify_object` and proven with a `get_snapshot`
along the bolt axis showing the bore in both parts (`mechanical_design`).

**Every fastener hole is verified on EVERY separate body, on BOTH joined objects, and each
pair for coaxiality in the assembly.** In a composite link a bolt crosses one hole in each
body, so a hole is proven where it physically is — on the body that owns it, never on the
`Std_Part` as a whole: a `get_snapshot` viewed **perpendicular to the fastener axis** (looking
along the hole, so its circle is seen from above) plus `measure_geometry` of the diameter and
the `center`/`axis`. The holes are then enumerated on **each of the two joined objects** —
clearance/counterbore in the part the fastener crosses, threaded/pilot/insert in the part it
takes — and matched one-to-one: holes on one side only, or of a different count or pitch, are
not a mounting. Every matched pair is proven in the assembled position: one snapshot along the
same axis with both parts in place must show the near hole centred inside the far one. Two
individually correct holes whose axes miss each other leave the bolt standing in the air — a
defect fixed in the geometry (`modify_object`), never by moving the link.

### Tool descriptions are one-line summaries

Every tool carries a **summary of at most 20 words** — what it does, nothing more.
The rest (preconditions, pitfalls, result fields) lives in the **`tools_descriptions`**
topic, which `topic='all'` already includes; requesting it alone is the cheaper way
to re-read one tool. Schemas are trimmed the same way: type, format and the one
caveat that changes how a value is chosen.

## Long-running calls and timeouts

`create_object` / `modify_object` run the script synchronously inside FreeCAD and
return ONE JSON result at the end — there are no progress notifications, so a long
call simply looks silent. Most links build in seconds; a boolean- or fillet-heavy
body, a large `doc_recompute` or a whole-assembly `get_snapshot` can take a minute
or more.

A call exceeding the **client's** JSON-RPC timeout is aborted by the agent, not by
FreeCAD, and reported as:

```
MCP error -32001: Request timed out
```

The work keeps running in FreeCAD, so never repeat the call blindly: inspect first
(`list_scene_objects`, `get_objects_info`, `doc_recompute`) to see whether the
objects were actually created — a second `create_object` would add a duplicate of
the same part, while a second `modify_object` may fail because its target already
changed.

Practical consequences:

- keep every call small — ONE link per `create_object` — so a timeout never costs a
  whole assembly;
- raise the client's per-request timeout when a build needs longer: the HTTP entry
  in `.mcp.json` takes a `"timeout"` in seconds, and a stdio client has its own
  setting;
- after a timeout resume from the observed state: continue with the next link, or
  repair the half-built one with `modify_object`.

## Threading: every tool runs on the main GUI thread

The HTTP server runs in a background thread, but FreeCAD's document and GUI APIs
must only be touched from the main GUI thread. The bridge
([`main_thread.py`](../freecad/cross/mcp/main_thread.py)) therefore marshals every
tool call onto the main thread through a queued Qt signal and blocks the worker
until the result is ready.

The main thread is identified with `QCoreApplication.instance().thread()` (and a
`threading.get_ident()` recorded at import), **never** with
`FreeCADGui.getMainWindow()`. FreeCAD 26.3+ rejects that GUI API outside the main
thread and raises an uncaught `Py::RuntimeError` that aborts the whole process
(`terminate called after throwing an instance of 'Py::RuntimeError'`). The
`QCoreApplication` route is safe from any thread and works on both FreeCAD 1.1.x
and 26.x.

## Error reporting (no blocking dialogs)

MCP tools never block on a GUI dialog. While a tool runs, the bridge
([`main_thread.py`](../freecad/cross/mcp/main_thread.py)) suppresses the
workbench's `QMessageBox` popups (console output is kept) and records their text:

- a raised error carries the recorded text, so the agent sees the real reason;
- a falsy result with recorded messages raises a `RuntimeError` with that text;
- a successful tool adds non-fatal messages under `messages`.

Interactive confirmations are suppressed too (no human is available, so
`ask_confirmation` answers "Yes"). Called from the GUI, the dialogs appear as
before.

## Example agent prompt

```
Build the robot "arm" (project document "arm"). Use the objects already in the
document; take the missing parts from the step.parts library with
download_step_part_to_doc; model whatever is still missing with create_object,
one link at a time, each with the interfaces it needs to be attached to its
neighbour and with the actuator of its joint, its seats, fasteners and any
transmission designed into the neighbouring links. Then create a robot "arm"
with three links (base, link1, link2) and two revolute joints about the Z axis;
positioning is done by the positioning tools. Then set the steel material on all
links, compute mass and inertia, and take a 3D view snapshot.
```

## Settings and dependency

- The server port is stored in the workbench parameters (`mcp_server_port`,
  default `8006`) and editable in the **MCP Agent** dialog; the host defaults to
  `127.0.0.1`. Defaults (host, port, endpoint, env var names) live in
  [`config.py`](../freecad/cross/mcp/config.py), shared by the HTTP server and
  the stdio bridge.
- The `mcp` package is installed **lazily** — on the first start of the MCP
  server, not at workbench start — keeping FreeCAD start-up fast.
- Requires **mcp 2.x** (in 2.x `FastMCP` is renamed to `MCPServer`). Update with
  `pip install -U mcp` if 1.x is installed.

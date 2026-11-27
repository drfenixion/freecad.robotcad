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

The imported object is used **as is** — never re-modelled, never taken apart. A
composite library part imports as a **`Part`** (`App::Part`) of the real product's
bodies: ONE INDIVISIBLE PRODUCT, whose inner objects are **never moved, rotated,
positioned or linked separately** and never become robot links of their own — the
`Part` is **exactly one robot link** (`create_links_filled(robot, [<Part>])`). It is
the **authority** for the links around it: `measure_geometry` on its faces, bores and
bolt patterns gives the FIXED constraints the seats are built from. The library has
**no detailed wheels** — find the wheel's servo/motor and model the wheel itself.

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
  depth-of-discharge margin, e.g. 80 %) by that power. It must give at least **3 hours** for a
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
  or a lid, on standoffs whose holes fall exactly on the board's own hole pattern, with the
  clearance of its tallest component and its connectors and a cable passage;
- **the camera is a ready-made module in a protective cover** — the module (a real PCB with
  its lens, hole pattern, flat flexible cable and connector) is enclosed in a housing, the
  main body or a separate camera block bolted to its link, whose only opening is the one for
  the lens: centred on the measured optical axis, coaxial with the lens barrel, with nothing
  in front of it. The block has its own fasteners and a passage for the flex cable.
- **a box that holds boards is closed by a lid on screws, sized from its content** — every
  electronics box has a removable lid, its own body on a mating land, held by standard screws
  into the box's bosses, with an opening big enough to put the boards and the battery IN with
  the box assembled (`mechanical_design`);
- **the wires are objects in one `WiringHarnesses` folder, never robot links** — every cable,
  adapter lead and connector body is its own object collected in the top-level
  `App::DocumentObjectGroup` named exactly **`WiringHarnesses`**; a wire is never put through
  `create_links_filled`, never becomes a `Cross::Link`, never gets a joint and never enters
  the kinematic tree (a fake degree of freedom that breaks the URDF/SDF chain).
  `set_robot_visible(robot, hide_other_objects=True)` treats that folder as an **exception**:
  the folder and every object in it stay **visible** together with the robot even though
  everything else is hidden;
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
- **the final report says what each board DOES** — in the electronics summary table one short
  line per component names its **purpose in this system** (the rail it regulates, the motors it
  drives, the quantity it measures, the device it talks to), not the catalog description;
- **a board needs no mass of its own** — every PCB link is marked
  `MaterialNotCalculate = True` before the mass calculation, because a board carries hundreds
  of nested bodies and the inertia calculation can run far too long; the exclusion is
  implemented by the `Cross::Link` property and the boards are **named** in the final report
  (`general_algorithm`, `materials`).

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

- **Actuator on a fixed object (stator side).** The link that carries the actuator gets a
  real seat: a mounting **face** with a **boss, spigot or pocket** that locates the body,
  and the **bolt pattern** copied from the measured catalog part (count, pitch, thread) with
  clearance holes and enough material around it. The reaction torque is taken by the
  interface (spigot, clamp, dowel), not by the screws alone; the cable exit stays reachable.
- **The seat alone never fastens the actuator — it is bolted down.** A face, boss or spigot
  only centres and locates the housing; the body is held by **screws**, so the neighbouring
  link carries the **response holes** of the actuator's own fastening holes, drilled one per
  hole on the measured pitch and **coaxial with them one-to-one in the assembled position**
  (the actuator's through hole over a clearance hole with a head/nut recess and a thread,
  pilot or insert — or its own thread over your clearance hole), with a free bolt path and a
  head a tool can reach. An actuator resting on a perfect seat with no response holes, or with
  holes that do not line up with its flange, is **not fastened**; the fix is the geometry with
  `modify_object`, never a shifted actuator. An actuator with no usable fastening hole is held
  by a **designed clamp, collar or bracket** around its measured envelope, a real part with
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
- **Mounts are drilled for standard fasteners.** Every mount, bracket, flange, pedestal,
  board standoff and lid seat carries **holes for standard fasteners** — M2, M2.5, M3, M4,
  M5, M6 or M8 as the load requires — on the standard pitch of that pattern (a 25 mm grid where
  the pattern is free, the part's own hole spacing where it is not), with a clearance hole
  plus a head/nut recess in the part it crosses and a threaded, pilot or insert hole in the
  part it takes. A mount without its holes is not a mount.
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
  or a lid, never bolted to the outside of a link. A board with no space, no standoffs or no
  screw holes under it, or a board left bare on a link, is a defect of the housing
  (`electronics`).
- **The camera module gets a protective cover with a lens opening.** A camera is a ready-made
  catalog **module**, and it is enclosed in a housing — the main body or a separate camera
  block with its own fasteners and a passage for the flex cable — that covers the board on
  every side and carries a real opening for the lens only: centred on the measured optical
  axis, coaxial with the lens barrel and clear in front of it, so the lens sees through and
  may protrude. A bare module, a module behind a closed wall or a cover whose opening misses
  the lens is a defect fixed in the geometry with `modify_object` (`electronics`).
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
- **Buildable and serviceable.** Every fastener is reachable by a tool, every part can be
  inserted and removed without dismantling the assembly, the actuator can be swapped behind
  its service opening, and the cable can be routed out.
- **Prove it** — measure the mating faces, bores and bolt patterns with `measure_geometry`,
  photograph the seat **with the part in it**, confirm coaxiality/concentricity
  (`step_parts` §3) and check `check_overlap` for interpenetration (`inspection`).

A part that merely touches its neighbour, an actuator with no modelled seat and no fasteners
in the carrying link, an actuator whose seat has no response holes for its own fastening
holes, an output that drives nothing, two wheels that intersect each other or the hull, a wheel
axle set high in the body so the radius buys no ground clearance, or a mounting that exists only
as a flat face is a **defect of the mechanical design**: the geometry is fixed with `modify_object`,
never the placement and never the snapshot. The rules are stated ONCE in the
**`mechanical_design`** topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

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

**The one exception is the `WiringHarnesses` folder** (`electronics`). The harnesses are
not robot links and never may be, but they are part of the picture: the folder and every
object that draws inside it stay **visible** together with the robot even when
`hide_other_objects` is `true`. The tool finds the container by its Name or Label, walks
the links, bodies and Tips it draws, keeps them open, and reports them back in
`wiring_harnesses` and `harness_objects` — so a harness missing from the screen is visible
in the result. Do not work around this by naming the folder something else or by turning
the wires into links.

Only the **top-level** objects of the document are closed: `doc.Objects` is walked and
nothing below it is touched. A hidden top-level container draws none of its children, so
the screen is already exactly the robot, while the tree under it keeps its own visibility
and comes back intact when the container is shown again. Descending into the chain down to
each `Tip` would leave bodies switched off behind a container, and revealing that container
would not bring them back.

### Robot structure

A robot is a **tree** whose nodes are **links** (`Cross::Link`) and whose edges are
**joints** (`Cross::Joint`) between them. Every link except the root hangs on exactly
one parent joint, and a joint sits between a parent link and its child link.

Two placements define that tree:

- **`Origin` property of a joint** — sets the transform between the joint and its
  **parent**;
- **`MountedPlacement` property of a link** — sets the transform between the **mesh
  coordinates** and the link's origin.

**The placement of a link or a joint is cumulative** — it is the product of the
`Origin` of every parent joint up the tree plus its own `Origin` /
`MountedPlacement`. One edited value therefore moves the whole subtree below it, and
a value that looks right in a straight chain is wrong for a branch of the tree.

Because of this, **do not set `Origin` or `MountedPlacement` directly**: use
`set_placement_between` and `set_placement_between_sensor_link_and_parent` instead.
The positioning tools compute the coordinates of the reference surfaces themselves and
write the result into the right property, so the cumulative chain stays consistent.
Touching the properties by hand (`rotate_object` included) is only for correcting an
object that the positioning tools have already placed.

**A joint sits in the contact zone of the two links it joins.** The joint `Origin` — its
centre and local Z axis — belongs on the shared mounting interface the two links are built
with (mating faces, bearing or bushing seat, shaft/bore, flange, clevis ears), inside the
region where their envelopes actually meet and where the mechanism is modelled. A joint
floating in the air between two separated links, buried deep in one body, or on a face the
other link never reaches has no material on one side — a bearing with no housing, a pin
through nothing — and is a placement defect: fix it with `set_placement_between` on the
references that truly touch, or rework a missing seat with `modify_object`, never by dragging
the links together to make it look seated. That same contact zone carries the mounting holes
of **both** links (`mechanical_design`).

### Position of a part

Only the positioning tools decide the final position (`set_placement_between`,
`set_placement_between_sensor_link_and_parent`, `rotate_object`), verified with
`measure_geometry` and `check_overlap`. Where an object sits is irrelevant: never
reject or re-model a part for it. Describe a part in the modelling code by its
**shape, size and mounting interfaces**, never by absolute coordinates.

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
- **Functional body split, standard holes.** A link is one functional body; only a lid, a
  transmission element, a bolted mount / bracket / pedestal, a fastener, a purchased part
  and an electronics board are separate objects. Every mount carries holes for **standard
  fasteners** (M2…M8) with clearance, head recess and a matching threaded/pilot/insert hole
  (`mechanical_design`).
- **Actuator room and cable routing.** The actuator sits inside the housing with the space
  its **connector and plug** need; every sensor cable entering the main body passes through
  a modelled **technical hole** (grommet seat) in that wall, and the housing reserves a flat
  mounting area with standoffs for the **control boards** the installed actuators and
  sensors require (`mechanical_design`).
- **Electronics inside, camera covered.** Every control board — a driver per actuator bus,
  the host / SBC, the IMU and the power distribution board — is a real catalog part mounted
  **inside** a housing on standoffs, never bare on the outside of a link; a camera is a
  ready-made **module** enclosed in a protective cover (the main body or its own block) whose
  only opening is a real lens opening, centred on the measured optical axis and coaxial with
  the lens (`electronics`).
- **Wheels never touch each other and the axles sit low.** On a wheeled robot no tire may
  intersect another tire, the hull or a fender: the wheel set is proven with a `top` plus an
  `isometric` snapshot with **ALL** wheels installed, and the wheels of **one side** are
  checked **pair by pair** with `check_overlap` — a shared axle, a tandem pair or a close bogie
  is where the interference hides. The **axles sit in the lower part of the chassis**, so most
  of the radius stays below the body as ground clearance; axle height against wheel radius is
  measured with `measure_geometry` and read on `top`/`side` snapshots. An intersection or a
  high axle is fixed in the geometry with `modify_object` (`mechanical_design`).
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
mountings that join the parts), `tools_descriptions` as the
per-tool reference and `best_practices` last as the checklist. Every rule is stated
ONCE, in the topic named after the build step it belongs to, and the other topics
only reference it — so a step topic is read when that step is worked, not before.

Outline: **Step 0** plan the links (each with its neighbour interface, joint
mechanism, **actuator chosen for its task with its numbers**, placement reference,
mirroring risk, functional dimension and snapshot set; for a box that holds boards, a
battery or other internals also the **removable lid on standard screws** with its land,
its opening sized from the content, and the **harness objects with their spatial names**
in one `WiringHarnesses` folder, never as robot links); **Phase 0** create the
single project document; **Phase A** bring in the ready-made parts, announce where
the parts come from and build each missing link with `create_object` one at a time,
snapshotting its objects from `front`, `top` and `left` immediately after each call;
**Phase B** run the main algorithm — housings get their lid, every board link is marked
`MaterialNotCalculate = True`, the harness plugs into the real connectors and
`calculate_mass_and_inertia` runs **after** that exclusion. Keep the plan and the
per-link state in context and do not compress it on context compaction.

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

The finished robot closes with the mandatory **final-report tables**, always with units:

- **Power budget** — one row per consumer (every actuator, board, sensor, receiver and
  regulator) with its `V`, `A` and `W`, followed by three summary rows in this order:
  **«Общее потребление»** (total consumption, `W` and the `A` drawn from the pack),
  **«Суммарное снабжение аккумуляторов»** (total battery supply, usable `Wh` and the
  continuous `A` it can deliver), and the **estimated autonomy** in `h`/`min`
  (usable `Wh` ÷ total `W`) — checked against at least **3 h** for a wheeled robot and
  **30 min** for a multicopter.
- **Bill of materials** — one row per ready-made component actually used (every board,
  actuator, battery, camera module, sensor and other purchased part **and every cable, adapter
  and connector** that joins them) with its label, role, the **endpoint(s) it connects** and the
  **interface** it uses (signal/protocol, connector family and pin count, `V`/`A`), and its
  **approximate price in USD**, and a last row with the **total sum in USD** — so the table
  doubles as the wiring map of the robot. State under the table that the prices are indicative
  catalog/retail figures, with the currency and date.

- **Electronics summary** — one short line per electronic component with its **purpose in THIS
  system** (what it does in the built robot, not the catalog blurb): the `V` rail it makes, the
  motor set it drives, the quantity it measures, the link it carries, the device it talks to.
  Add no new columns and no datasheet text — one line, one component.
- **Excluded from mass/inertia** — the printed circuit boards, **named**, together with the
  reason: their link carries `MaterialNotCalculate = True` because a board has many nested
  bodies and the calculation can run far too long. Never report a mass or inertia figure for an
  excluded board, and never hide the exclusion.

The report also confirms in one line that every required actuator and battery is present and
mounted, that the board set covers voltage conversion, control, sensing and communication, and
that every connected pair has a decided interface and a cable or adapter behind it.

The rule is stated in the `general_algorithm` topic (REPORTING block) and is
part of the `best_practices` checklist.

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
body (see "Robot structure"); both links carry the mounting holes of that seat, checked there
(`mechanical_design`).

### Positioning and measurement

| Tool | Summary |
|---|---|
| `set_placement_between(target, ref1, ref2, move)` | Join the child reference onto the parent reference by centers. |
| `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` | Connect a sensor link to its parent and aim it along local X. |
| `set_placement_vision_mode(robot)` | Show only Real elements, hide Visual and Collision. |
| `set_robot_visible(robot, hide_other_objects)` | Show the whole robot's element chains; `hide_other_objects` (default `true`) hides the other **top-level** objects, not their trees — the `WiringHarnesses` folder and the objects in it stay visible. |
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

**Sensors must never block each other's view.** No sensor may look at the back of
another one: place it **above, below, to the left or to the right** of the other
sensor so the fields of view do not intersect — never back-to-back, never in the
shadow of a neighbouring sensor. A **circular sensor such as a lidar** needs free
space in **every** direction: mount it at the highest point with nothing around its
scan plane. Prove it with one snapshot per sensor plus a `top` and two opposite
`side` views of a lidar; if the view is blocked, reposition the sensor (or rework
the body with `modify_object`) — a negative `check_overlap` is not proof that the
view is clear.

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

An **actuator is never accepted on its seat alone**: before the carrying link is written, the
external fastening holes of the measured catalog part are recorded one by one (diameter,
`center`, `axis`, depth/thread) and the link reproduces them as **response holes**, coaxial in
the assembled position. The targeted snapshot of the seat must show the actuator's holes over
the link's holes; an actuator with no external fastening hole gets a designed clamp, collar or
bracket. The rule is in the `mechanical_design` and `actuators` topics
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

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

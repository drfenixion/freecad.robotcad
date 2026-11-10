# MCP Agent (Model Context Protocol)

RobotCAD provides an **MCP server** that lets an external LLM agent (Roo, Cline,
Continue, Claude Desktop, ...) control the RobotCAD document: create robots,
links, joints and collisions, position and rotate objects, set materials,
compute mass/inertia, measure geometry and take 3D view snapshots.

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

### Ready-made parts: the `download_step_part` tool

A link that is a **purchasable component** — servo, motor, gearbox, bearing,
linear rail, ball screw, fastener, standoff, electronics board, connector — and
every **actuator** of a movable joint is **found**, not designed. The MCP tool
`download_step_part` searches the hosted `https://api.step.parts` catalog and
downloads the manufacturer STEP file:

```
download_step_part("STS3215 servo", out_dir="<project dir>")
download_step_part(part_id="<part id>", out_dir="<project dir>")
download_step_part("bearing 608zz", download=False, limit=5)   # search only
```

It returns `items` (`id`/`name`/`standard`/`attributes`/`stepUrl`/`sha256`) when
searching, or `downloads` with the saved `path` and the verified checksum. Query
tokens are ANDed, so start specific without adding every facet; facets are
`tags`, `categories`, `families`, `standards` (values ORed inside a facet). Retry
aliases for named actuators (`STS3215` / `ST3215` / `3215` /
`families=["feetech"]`) before reporting a miss. A miss counts **only** when the
API answered (`items: []`) — a network failure is reported as an error and is
inconclusive.

The tool writes only inside `out_dir` (system temp directory by default),
verifies the published SHA-256 checksum of every download and refuses to
overwrite an existing file unless `overwrite=True`.

The downloaded STEP is then brought into the active document with
[`import_step_file(path, name)`](../freecad/cross/mcp/tools_registry.py) and used
**as is**: a catalog part is never re-modelled with GenCAD, only positioned. The
result reports the measured envelope (`size_mm`, `volume_mm3`, `solids`) and the
created Labels; the mating values (bore/shaft diameter, bolt-hole circle, flange
pattern, mounting face) come from `measure_geometry` on the imported
subelements. Those numbers are the **fixed constraints** for the links designed
around the part.

**Quality gate:** a catalog record may be only a primitive envelope (a box or a
cylinder without shaft, bolt holes or mounting seats). Inspect the imported part
and reject it if it is not a detailed model of the real component — search for
another record before falling back to GenCAD.

**The library has no detailed wheels.** A `wheel` record is at best a primitive
disc: no rim, no hub, no bolt holes, no tread — it cannot drive anything. Search
the library for the wheel's **servo/motor** instead (its shaft diameter and bolt
pattern are the wheel interface) and **model the wheel itself** with GenCAD: tyre
with tread, rim, hub with the axle bore and the bolt pattern, weight-optimised
web/spokes. In Assembly mode (no GenCAD) a detailed wheel is a **reported
blocker**, never a catalog primitive.

**A ready-made part dictates its neighbour's mounting seats.** Before describing
the link that carries it, **measure** the imported part:
`get_objects_info([part])` for the mounting faces and their centers,
`measure_geometry(...)` for the exact values — bore/shaft diameter (`radius` on a
cylindrical face or circular edge), bolt-hole pitch circle, boss and flange
footprint, mounting-face offset. The neighbour link reproduces those numbers as
its seats (a bore of the measured diameter at the measured offset, holes on the
measured pitch circle, a pocket for the envelope, room for the cable exit). A seat
estimated by eye does not take the part.

**Every mount is verified with a targeted snapshot.** Once the link with its seat
is installed, capture the seat together with the inserted part
(`get_snapshot(object_name=<link>, subelement='<real_link>.<inner>.<feature>.FaceN')`)
and add `measure_geometry` on the mating circles: the shaft/bore, pin/hole and
bolt pattern must be **coaxial and concentric**. An eccentric rim, a one-sided
gap, a boss showing on one side only or a tilted mating face means the seat is
shifted — fix the **seat** in the geometry (GenCAD `modify_model`); never shift
the link or the part to hide it.

The full procedure is the `step_parts` topic of
`instructions_to_work_with_tools`.

### Second server: GenCAD MCP — and the two working modes

RobotCAD builds the robot; it does **not** design the parts. What the library
cannot supply comes from the **GenCAD** workbench, which exposes its own MCP
server (`create_model`, `modify_model`, `list_documents`) — start it from its
own toolbar/dialog and register it under a second name (`"gencad"`).

There are exactly two modes, and **the agent must announce which one it is in in
its very first message**:

| Mode | GenCAD MCP | What the agent may do |
|---|---|---|
| **Assembly mode** | **not connected** | Assemble ONLY from the ready parts: the objects already in the document plus the library parts from `download_step_part`. **All part-creation instructions are ignored**: no geometry is modelled, no `create_model`/`modify_model`, no `create_objects_by_code` with self-written code. A missing part is reported to the user as a blocker. |
| **Generation mode** | **connected** | The same assembly flow, plus every part that neither the document nor the library provides is designed with GenCAD (Phase A). |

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
it). GenCAD works in its own document; move the part out with
`move_objects_to_document(object_labels, document=<project>)` (the children of a
container travel along), then close the emptied document with
`close_document(name, discard_changes=True)` — without that flag a non-empty or
modified document is refused.

Generated code may leave a feature that cannot recompute (`No edges specified` on
a chamfer is the usual one). The move REPAIRS such a part instead of refusing it:
the failing dress-up is suppressed, the pads and pockets behind it are re-based
onto the last healthy feature. That is not an error — never regenerate a part
only because `repaired`/`repairs` is non-empty; the list names the missing
detail, so compare the body volume with the expected one first.

### Position of a part

Only the positioning tools decide the final position (`set_placement_between`,
`set_placement_between_sensor_link_and_parent`, `rotate_object`), verified with
`measure_geometry` and `check_overlap`. Where an object sits is irrelevant: never
reject or re-model a part for it, never ask GenCAD for coordinates — only for
shape, size and mounting interfaces.

### Five rules: mechanics, drives, clearance, dimensions, weight

- **Real mechanics.** Every movable joint is a buildable mechanism — shaft in a
  bearing, pin through clevis ears, rail + carriage, screw + nut, gear pair with
  matching module and centre distance. Two flat faces are not a joint: mating
  sizes match (shaft/bore, pin/hole, rail/slot), the motion is free over its full
  range and there is room for the actuator.
- **Actuators and force transmission.** Every **active** part is driven by a real
  actuator: a rotary servo/motor (+ gearbox) for a revolute/continuous joint, a
  linear actuator (screw + nut, belt, rack) for a prismatic one. The drive-to-link
  connection is **designed** from the actuator's real dimensions and mounting
  seats (envelope, shaft/bore, bolt pattern, mounting face, cable exit) quoted
  from the catalog part or datasheet. Torque/force must physically **reach** the
  link: shafts, gears, belts and pulleys, couplings, lead screws and nuts,
  bearings and their seats are part of the design, verified with snapshots and
  `measure_geometry`.
- **No overlap with the parent link.** No part of a movable link may penetrate its
  parent over the whole joint range — `check_overlap` is a hard gate.
- **Functional dimensions.** Size matches purpose: wheels protrude **below** the
  chassis, a lens sits **outside** the body, a lidar scan plane is free, a foot
  reaches the ground, a gripper reaches its object. Fix the attachment point first,
  the geometry with GenCAD second.
- **Weight-optimised mechanics.** A link is a **part**, not a primitive: material
  only where it carries load (ribs, pockets, lightening holes, thin webs) plus
  every functional detail (tyre **tread**, gripper pad **texture**, bosses, bolt
  holes with clearance, bearing seats, chamfers, fillets). A bare primitive is a
  placeholder and must be reworked.

A link next to a **ready-made part** takes its interfaces and drive mechanism as
given — bolt spacing, bore/shaft diameter, flange pattern, room for the actuator
and its cable exit — **measured** on the imported STEP (`get_objects_info` for the
mounting faces and centers, `measure_geometry` for the diameters, pitch circle and
offsets), never estimated, and reproduced as the link's **mounting seats** (a bore
of the measured diameter at the measured offset, holes on the measured pitch
circle, a pocket for the envelope). If neither a ready-made part nor the parts at
hand can satisfy the rules, GenCAD generates or reworks the link (`modify_model`)
and the Phase A loop is re-run — **in Generation mode only**; in Assembly mode the
requirement is a blocker instead. Never fake an interface with a flat face, never
accept a robot that cannot stand on its wheels, has no drive behind its movable
links or is assembled from primitives.

A **wheel** is never taken from the library: the catalog has no detailed wheels (a
`wheel` record is a primitive disc without rim, hub, bolt holes or tread). The
library supplies the wheel's **servo/motor**; the wheel itself is a designed link —
tyre with tread, rim, hub with the axle bore and bolt pattern taken from the
measured shaft.

Subelement references are Name-based:
`<real_link>.<inner_link_name>.<feature>.<subelement>`, e.g.
`real_l_chassis001_.chassis001.Box.Face3` — build them from `Reference.prefix`
of `get_objects_info([link])` plus `.FaceN`/`.VertexN`/`.EdgeN`, never guess the
inner name (links from one body share it: all wheels → `wheel001`). A robot link
(`l_...`) is never a reference.

### Verify with snapshots

No link and no installation is accepted on a tool result alone: **look at it** —
`get_snapshot` from at least `isometric`, `top`, `front` and one `side`.

Parts installed **symmetrically on both sides** (wheels, arms, sensor pods,
brackets) are **not interchangeable**: a wheel has a hub and a rim side and must
face the chassis with the right one. Snapshot each side and compare — mirror
images are expected; a hub facing outwards on one side is a defect even when
`check_overlap` passes, fix with `rotate_object(<link>, 'x', 180)` and re-check.

**Targeted sub-element snapshots.** Mounting seats, attachment points and joint
axes are too small for a whole-body view. Pass the full path —
`get_snapshot(object_name=<link>, subelement='<real_link>.<inner>.<feature>.FaceN')`
(`EdgeN`/`VertexN` work too) — and the view is fitted to the owning object first,
then the camera is offset towards that sub-element by `gap_mm` (default **30 mm**,
clamped **30…100 mm**) and kept **outside** the contour. Other objects are hidden
for the capture and restored afterwards.

**Check every mount for coaxiality this way.** After a link carrying a seat for a
ready-made part is installed (wheel on its servo, bracket on its boss, bearing in
its housing), take a targeted snapshot of the seat with the part in it and confirm
with `measure_geometry` that the mating circles are concentric and the axes
collinear. A rim eccentric on one side, a gap on one side only or a boss flush on
one side only is a shifted seat: re-measure and rework the **seat** (GenCAD), do
not compensate by moving the link.

**Something missing from a picture is usually hidden**, not absent: a body or its
`Tip` may be hidden. Read `visibility` / `tip_visibility` from `get_objects_info`
and call `change_visibility(object_labels, visible=True)` before concluding the
geometry is wrong.

**Document health.** `doc_recompute()` returns the console errors of the
recompute plus the objects left in an Error/Invalid state (`Wire is not closed.`
and `Link broken!` are reported). An error names a broken object: **fix it, or
delete it and recreate it** — never leave it in the document.

The source of truth is the `general_algorithm` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py): write
it as a TODO list and work through it in order; the sections below only add tool
reference detail.

- **Step 0 — plan.** Split the robot into **links**: every link is its own TODO
  item, each recording its type (moving/fixed), purpose and size, its
  **connection with the nearest neighbouring link** (mating interface and sizes,
  joint type, mechanism, motion clearance), the placement reference, the
  mirroring risk, the functional dimension, the weight-optimised design and the
  snapshot set. Every **purchasable component** is planned as a `step.parts`
  search item whose found dimensions, interfaces and drive mechanism become FIXED
  constraints for its neighbours; **wheels are never such an item** (the library
  has none detailed enough) — they are planned as GenCAD links whose axle bore and
  bolt pattern come from the measured servo. Everything else is a GenCAD item. A
  joint without a mechanism, a size contradicting the purpose or a link planned as
  a primitive is a planning error.
- **Phase 0 — the project document.** Create/activate the single project document;
  everything moves there and every other document is closed.
- **Phase A — links (parts) availability.**
  **A.1 ready-made parts first:** for every purchasable link and every actuator
  run `download_step_part(...)`, download the STEP of an exact or near-exact
  match and import it with `import_step_file(path, name)`; use it **as is**,
  reject a primitive-envelope record, and record its catalog id, `size_mm` and
  interfaces in the plan. A miss counts only when the API answered.
  **A.2** check the **GenCAD MCP** connection and **announce the working mode in
  the first message**: without GenCAD it is **Assembly mode** — assemble only
  from the library and the document's parts, model nothing, report missing parts
  as blockers, and go on to Phase B.
  **A.3** compare the plan with the document (`list_scene_objects`): reuse what
  is there, mark what is missing, and **measure every ready-made neighbour** —
  `get_objects_info` for the mounting faces and their centers, `measure_geometry`
  for the bore/shaft diameter, bolt-hole pitch circle, boss/flange footprint and
  face offsets. Those exact numbers are the seats of the link designed around the
  part: a bore of the measured diameter at the measured offset, holes on the
  measured pitch circle, a pocket for the envelope.
  **A.4** bring the missing **one link at a time** to its target shape:
  `create_model` (one call per link, part in a `Std_Part`, mounting interfaces
  for the neighbouring link — a ready-made neighbour quoted by its real values —
  and lightening details named) →
  [`create_objects_by_code`](../freecad/cross/mcp/tools_registry.py) →
  `get_snapshot` (`isometric`, `top`, `front`, one side) → `modify_model` if
  needed (max **3** corrections per link) → move the part into the project
  document, close the leftover GenCAD document.
- **Phase B — the main algorithm**, picking up the links of Phase A.

Keep the plan and the per-link state in context and **do not compress it** on
context compaction — it is the working memory of the algorithm. Judge a part
visually from the snapshots and keep the document healthy with `doc_recompute()`
at the end of every link.

## Tools

### Documents

| Tool | Description |
|---|---|
| `list_documents()` | Open documents with `Name`/`Label`/`Active`, object count and a sample of their Labels. |
| `create_document(name)` | New FreeCAD document, made active; an existing document with that name is activated instead of duplicated. |
| `set_active_document(name)` | Make the given document active — every other tool works on the active one. |
| `move_objects_to_document(object_labels, document, source_document='')` | Copy objects (with the children of a container) into the target document and remove the originals from the source, e.g. out of a GenCAD document. |
| `close_document(name, discard_changes=False)` | Close a document without saving. A non-empty or modified document is refused unless `discard_changes=True` confirms that everything in it is discarded. |

### Creation

| Tool | Description |
|---|---|
| `create_robot(name)` | Empty `Cross::Robot`. |
| `create_link(robot, name, add_to_robot)` | Empty `Cross::Link`, optionally added to the robot. |
| `create_links_filled(robot, object_labels)` | Links filled with Real/Visual from existing objects (given by `Label`), in the given order. |
| `create_joint(robot, name, parent_link, child_link, type, lower, upper, effort, velocity)` | Joint between two links, with type and limits (deg/mm). `name` applies ONLY to a joint without links; with both links the joint is named automatically. No `axis` parameter — orient local Z with `rotate_object`. |
| `create_joints_filled(robot, link_labels_in_order, connect_type)` | Joints over the given link Labels: `chain` (consecutive) or `spider` (all to the first). |

### Joints, materials, inertia

| Tool | Description |
|---|---|
| `set_joint_values(robot, values)` | Joint ROS names (or Labels) → degrees (revolute) / mm (prismatic). |
| `set_material(object_name, material_card_path, density, card_name)` | `.FCMat` path or material name; density from the card if omitted. |
| `calculate_mass_and_inertia(robot_or_link_labels)` | Mass, inertia, center of mass (robot Label or link Labels). |

A joint rotates around its **local Z** (revolute/continuous) or translates along
it (prismatic); orient that Z by rotating the **joint**, never the link.

### Positioning and measurement

| Tool | Description |
|---|---|
| `set_placement_between(target, ref1, ref2, move)` | **Primary positioning method**. One reference on the parent, one on the child, joined **by their centers**. Only the two references are selected. `move='leaf'` (default, final chain element) / `child_branch` / `parent_tree`. Never on a camera-like sensor link; a link with only a **horizontal lidar** IS positioned here, then its parent joint is rotated about Z. |
| `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` | **The only way** to connect a link-attached forward-looking sensor (camera, vertical lidar). Joins the references by their centers and turns the parent joint so the sensor looks along its local X. The roll about X must still be corrected. `sensor` may be the sensor or its sensor link. |
| `set_placement_vision_mode(robot)` | Show only Real elements, hide Visual/Collision. Call before positioning. |
| `rotate_object(object_name, axis, angle_deg)` | Rotate a joint `Origin`, link `MountedPlacement` or LCS. Mirror a link across its parent with the LINK 180° about **X** (never Z — Z only spins it). |
| `create_lcs(link, subelement)` | LCS on a Real-element subelement. **Only on explicit request** — plain references suffice. |
| `measure_geometry(ref1, ref2, mode)` | Exact measurement in **millimetres**. With `ref2`: `distance` (real minimum gap), `center_distance`, per-axis `delta`, `closest_points`. Without `ref2`: `radius`/`diameter`/`center`/`axis` of a circular edge or a cylindrical/spherical/toroidal/conical face. Full subelement paths or LCS only. Use it for every value that must be exact — never estimate from bounding boxes. |
| `check_overlap(parent, child)` | Deterministic boolean `overlap` (a shared face is not an overlap), plus per-axis AABB intervals and `min_distance`. |

**Overlap check** is mandatory per child, after its joint is oriented and before
collisions/materials; on failure mirror the child and re-check. **Sides** are
defined as seen from BEHIND the object, looking forward.

**Seat coaxiality check** is mandatory per mounted part: after the link carrying
the seat is installed, take a targeted snapshot of the seat with the part in it
(`get_snapshot(object_name=<link>, subelement='...FaceN')`) and confirm with
`measure_geometry` on the mating circles that the shaft/bore, pin/hole and bolt
pattern are coaxial and concentric. An eccentric rim, a one-sided gap or a boss
flush on one side only is a shifted seat — rework the seat in the geometry, never
move the link to hide it.

**Snapshot check** is mandatory too, and it is the only real verification: after
the overlap check capture the child from at least `isometric`, `top`, `front` and
one side, and for parts installed symmetrically (wheels, arms, sensor pods)
capture **each side separately** and compare — they must be mirror images with
the correct face towards the chassis. A tool result never proves a part is
installed the right way round.

### Collisions

| Tool | Description |
|---|---|
| `create_collisions(link_or_robot, type)` | Several links/robots in ONE call. `type` is one type for all or a list parallel to `link_or_robot`. **Call without `type` by default** (`copy` = exact geometry). Primitives (`box`, `sphere`, `cylinder_x/y/z`, from the bounding box) only on explicit request. A robot covers all its links; its own links passed in the same call are dropped first. |

### Controllers and broadcasters (ros2_control)

Choose them from the robot's **purpose** and its **actuated joints**:

- Actuated joints → `joint_state_broadcaster` (`kind='broadcaster'`).
- Chassis → a drive controller for its wheels (`diff_drive_controller`,
  `ackermann_steering_controller`, an omni controller, ...) with its
  `*_wheel_names` / `steering_*_names` / frame parameters.
- Manipulator → `joint_trajectory_controller`; gripper →
  `gripper_action_controller` or a position/trajectory controller; other groups
  (pan-tilt, lift, ...) → a suitable trajectory/velocity/position controller.
- **Wheel separation** = distance between the **nearest facing inner faces** of
  the left and right wheel; **wheel radius** from the rim edge or cylindrical
  face. Measure both with `measure_geometry`.
- Distance parameters are in **metres** unless their `description` says otherwise
  — convert the millimetre measurement first.

| Tool | Description |
|---|---|
| `list_controller_types()` | Available controllers and broadcasters (`name`, `description`, `plugin_class_name`, `parameter_count`). |
| `create_controller(robot, type, name, kind)` | Add a controller or broadcaster. `type` = ROS controller name or plugin class; `kind` = `'controller'` (default) / `'broadcaster'`; `name` overrides the Label. |
| `get_robot_controllers(robot)` | Controllers and broadcasters on a robot. |
| `list_controller_parameters(controller)` | `full_name`, `type_fc`, `type`, `default_value`, `description`, `current_value`. A link/joint `current_value` reports the object name, a vector `[x, y, z]`, a placement `{x, y, z, q0..q3}`, a quantity its number. |
| `set_controller_parameter(controller, parameter, value)` | One parameter by full name; nested names joined with `'___'`. Joint/link parameters accept a name or a list of names. |
| `set_controller_parameters(controller, values)` | Several parameters at once. |

Typical flow: robot with links/joints → identify functional joint groups →
`joint_state_broadcaster` → per group: `list_controller_types()`,
`create_controller(...)`, `list_controller_parameters(...)`,
`set_controller_parameter(...)`.

### Sensors

A robot hosts `Cross::Sensor` objects (Gazebo sensors from `resources/sensors`)
attached to a `Cross::Link`, `Cross::Joint` or `Cross::Robot`. A sensor has **no
position of its own**: it is oriented by the parent joint of its element. Attach
each sensor where it **belongs by meaning** (camera on the head/end tool, lidar on
the chassis, encoder on the wheel joint, IMU on the base) — never the root link by
default.

**One link per sensor.** Every sensor needs its OWN link: its field of view is
oriented through that link's **parent joint**, so two sensors on one link can
never be aimed independently. Never share a link between a camera and a lidar,
and never attach a sensor to a link that also carries a functional part (wheel,
arm segment, gripper) — a sensor link carries nothing but its sensor. If none
exists, **create it**: `create_link(robot, '<sensor link>')`, a `fixed`
`create_joint` to the parent, then `create_sensor`. A joint sensor
(`force_torque`, ...) is the exception — no link, no position.

**Nothing in front of a sensor.** No link, bracket, cable guide, housing or other
sensor may stand in the field of view. Check the free space with `get_snapshot`
and `check_overlap`, **all around** for a 360° lidar (above and below the scan
plane too). A camera lens must protrude from the body, not sit flush or behind a
face. Move the sensor link or the obstructing part; if the geometry itself is in
the way, rework the part with GenCAD.

Choose the set (mutually exclusive, in this order):

1. What the user asked for.
2. Sensors already present in the source objects.
3. The **default set**: RGB-D camera (`rgbd_camera`) looking FORWARD plus a 360°
   lidar (`gpu_lidar`) on the chassis, and an RGB-D camera on the manipulator's
   end link aimed at the end tool (skip if no manipulator; no chassis → put them
   on the base link).

**Frame check (X = look, Y = left, Z = up)** — mandatory. Verify the parent joint
of the sensor's link by the `X`/`Y`/`Z` labels of `get_snapshot('<joint>')`:
X = look direction, Z = up **relative to the parent part**, Y = the frame's LEFT
seen from behind (a wrong Y means the frame is rolled). Correct by rotating the
**parent joint**: X tilts (sets Z up), Z spins (aims the sensor or lidar sector),
Y rolls (180° about Y if the sensor looks the opposite way). Verify the **PARENT
JOINT**, not just the sensor; any other orientation is a defect — fix with
`rotate_object` and re-check with `get_snapshot('<joint>')` plus a targeted
snapshot of the mounting face.

**How each sensor is installed in its working end link** — always into a real
working END LINK, never onto a random bracket face:

- **Camera** — into a **lens**-type end link, attached by its **BACK side** (the
  side opposite the optical opening), so the back face meets the camera plane and
  `set_placement_between_sensor_link_and_parent` aims the look axis correctly.
  A lens attached by its front opening or barrel side is a defect.
- **Lidar** — into a working end link such as a **rotating working body**,
  attached by its **BOTTOM face** (the base, opposite the scan plane). Position
  with `set_placement_between`, then rotate the parent joint about Z to aim the
  sector; the bottom face must be the mating face.

**Positioning an existing sensor link** (check first whether it and its whole
chain exist — do not recreate):

- Camera / vertical lidar → `set_placement_between_sensor_link_and_parent`.
- Horizontal lidar → `set_placement_between`, then rotate the parent joint about Z.

Creating a sensor does not build its kinematic structure: first build the
**dedicated sensor link** and its chain (`create_link` + a `fixed` `create_joint`
to the parent, or `create_links_filled` when a ready body exists), then
`create_sensor` on that link.

| Tool | Description |
|---|---|
| `list_sensor_types()` | Sensors grouped by attachment directory (`link`, `joint`). |
| `create_sensor(element, type, name)` | Sensor on a link, joint or robot. On a joint it needs no position; on a link it becomes a child sensor link already connected by a joint. It builds no kinematic structure — create the dedicated sensor link (`create_link` + `fixed` `create_joint`) first. |
| `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` | See above. Joint sensors are rejected; a horizontal lidar uses `set_placement_between` + a Z rotation. |

### Scene and snapshot

| Tool | Description |
|---|---|
| `list_scene_objects()` | JSON description of the scene (robots, links, joints, objects). |
| `get_objects_info(object_labels)` | Details for SEVERAL objects in one call, merged into `{objects: {...}, errors: {...}}`. Each entry has basic info, **`visibility`** and **`tip_visibility`** (`null` for objects without a tip such as links/joints), `Geometry` (global faces/vertices, `center_of_mass`, `surface_type`) and a `Reference` block with the exact `prefix` for subelement paths. An object or tip reported not visible will not appear in a snapshot. |
| `change_visibility(object_labels, visible, include_tip)` | Shows (or hides) several objects and, with `include_tip` (default `true`), also each build chain's `Tip` — a hidden tip keeps a body invisible in snapshots. Reports `previous_visibility`/`tip_previous_visibility` so the state can be restored. |
| `doc_recompute(document)` | Recomputes the active (or named) document and returns `{status, document, object_count, console_errors, problem_objects, duration_ms}`. `console_errors` are the error lines of the recompute (`Wire is not closed.`, `Link broken!`), `problem_objects` the objects/tips left in an Error/Invalid state. A reported object must be fixed, or deleted and recreated; never left in the document. |
| `measure_geometry(ref1, ref2, mode)` | See "Positioning and measurement". |
| `get_snapshot(width, height, format, object_name, view, isolate, subelement, gap_mm)` | 3D view as an MCP image block. `object_name` is resolved by **`Label` first, then `Name`** and fitted so it fills the frame; empty = whole scene. `view` = camera side: `isometric` (default), `axonometric`, `top`, `bottom`, `front`, `rear`, `left`, `right` (aliases `iso`, `axo`, `back`, `side`, `default`); the framing is kept and only the viewpoint turns. **Use at least `isometric`, `top`, `front` and one side for every link and installation**, and both sides for symmetric parts. `isolate` (default `true`) hides unrelated objects for the capture and restores visibility right after (the target's children *and* parents stay visible); `false` keeps the whole scene. Sensor FOV zones are hidden and a joint target hides other joints; a joint's axes are labelled `X`/`Y`/`Z`. **`subelement`** = full path `'<real_link>.<inner>.<feature>.FaceN'` (`EdgeN`/`VertexN` too) makes a sub-element capture: the owner is fitted first, then the camera is offset towards that feature, kept outside the contour, at `gap_mm` (default **30 mm**, clamped **30…100 mm**); other objects are hidden during the capture and restored. |
| `download_step_part(query, part_id, download, all_results, out_dir, filename, overwrite, limit, page, tags, categories, families, standards, timeout)` | Searches the hosted `https://api.step.parts` catalog and downloads a STEP file. Query tokens are ANDed; facets (`tags`, `categories`, `families`, `standards`) are repeatable. `download=false` returns `items`/`total`/`facets` only. A download returns `downloads[]` with `path`, `byteSize`, `sha256`, `checksumVerified`; writes only inside `out_dir` (temp by default) and refuses to overwrite unless `overwrite=true`. The catalog has **no detailed wheels**: a `wheel` hit is a primitive disc — search the wheel's servo/motor and model the wheel with GenCAD. |
| `import_step_file(path, name)` | Imports a downloaded **STEP** file of a ready-made part into the **active document** in one undo transaction (aborted on error). Returns `{success, document, path, created, bounds_mm, size_mm, volume_mm3, solids, transaction}`, the envelope and volume measured from the shape. The part is used **as is**: never re-model a catalog part, only position it. `name` (default: file stem) applies when the file imports as one top-level object. |
| `create_objects_by_code(code, name)` | Runs FreeCAD Python code produced by **GenCAD** in the **active document** in one undo transaction (aborted on error); returns `{success, document, created, console_output, transaction}`. **For GenCAD code only** (the `insert_into_active_document_code` of `create_model`/`modify_model`), **never** for agent-written code, and **only in Generation mode**. |
| `delete_objects(names)` | Deletes several objects (Labels preferred) in ONE transaction — the link loop drops a link's previous objects before corrected GenCAD code, and rejected parts are removed. **Content OWNED by them is deleted too** (`Group` — a body's sketch/pads/dress-ups, a container's children, elements inside a `Cross::Link`/`Robot` — plus `Origin` and its datums): `removeObject` deletes exactly ONE object, so a deleted body used to leave its feature chain parentless at the **construction-tree root**. Owned objects a surviving object still references are kept and reported in `kept` (clear it, e.g. `Link.Real = []`, then delete again). Returns `{success, document, deleted, cascade, kept, not_found}`. |
| `check_overlap(parent, child)` | See "Positioning and measurement". |

### Agent instructions

| Tool | Description |
|---|---|
| `instructions_to_work_with_tools(topic)` | Step-by-step agent instructions. `topic`: `all` (default) or one of `general_algorithm` (source of truth), `step_parts` (ready-made parts: search and download with `download_step_part`, import with `import_step_file`, use as is, reject primitive envelopes), `create_robot`, `positioning`, `joints`, `collisions`, `materials`, `controllers`, `sensors`, `inspection`, `best_practices`, and **`how_to_use_tools`** — the per-tool reference (preconditions, pitfalls and the result fields to read), returned **only when asked for by name**, so `all` stays lean. Does not modify the document. |

### Tool descriptions are one-line summaries

Every tool carries a **summary of at most 20 words** — what it does, nothing more.
Everything a summary cannot hold (preconditions, the pitfall, the verdict fields
of the result) lives in the separate **`how_to_use_tools`** topic of
`instructions_to_work_with_tools`, so request it for any tool whose behaviour is
not obvious. It is **not** part of `topic='all'`: the full instruction set stays
lean and the per-tool reference is paid for only when it is needed. The parameter
schemas are trimmed the same way and give the type, the format and the one caveat
that changes how a value is chosen.

## Long-running calls and timeouts

`create_model` / `modify_model` on the **GenCAD** server are slow by nature: an
LLM writes a script, FreeCAD runs it, and failures are retried with LLM-driven
fixes (up to `max_retries_of_fix_script`, default 5). One call regularly takes
several minutes, longer with a reasoning model or a cold start (the RAG index is
built once per process).

A call exceeding the **client's** JSON-RPC timeout is aborted by the agent, not
by FreeCAD, and reported as:

```
MCP error -32001: Request timed out
```

GenCAD makes that timeout configurable instead of relying on the SDK default:

| Where | Name | Default |
|---|---|---|
| GenCAD settings (`~/.freecad/GenCAD/config.json`) | `mcp_request_timeout_seconds` | `1800` (30 min) |
| Environment variable | `MCP_GENCAD_TIMEOUT` | — (overrides the setting) |
| GenCAD **MCP Agent** dialog | *Call timeout* spin box | 30 min |

Allowed range is 60 s – 7200 s. The value is re-read on every call, so a change
takes effect without restarting FreeCAD or the stdio bridge; it is written into
both generated configs (the HTTP entry gets `"timeout"`, the stdio entry gets
`MCP_GENCAD_TIMEOUT`). Some agents also have their own per-request timeout in
their settings — raise it there as well when using a non-`mcp` client.

Practical consequences:

- progress notifications arrive every ~10 s ("still running, Ns elapsed" — a long
  call is distinguishable from a hung one);
- at 80 % of the budget the server warns which setting to raise;
- if the client aborts anyway the worker keeps running: the generated document
  stays open in FreeCAD and the script is written to
  `cadomatic/generated/mcp_<id>_script.py`, so the work is recoverable.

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
Build the robot "arm" (project document "arm"). Generate the missing links
one at a time with GenCAD, each with the interfaces it needs to be attached
to its neighbour, move every part into the project document and close the
GenCAD documents. Then create a robot "arm" with three links (base, link1,
link2) and two revolute joints about the Z axis; positioning is done by the
positioning tools. Then set the steel material on all links, compute mass
and inertia, and take a 3D view snapshot.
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

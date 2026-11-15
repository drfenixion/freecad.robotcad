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

### Ready-made parts: the `download_step_part_to_doc` tool

A link that is a **purchasable component** — servo, motor, gearbox, bearing,
linear rail, ball screw, fastener, standoff, electronics board, connector — and
every **actuator** of a movable joint is **found**, not designed. The MCP tool
[`download_step_part_to_doc`](../freecad/cross/mcp/tools_registry.py) searches the
hosted `https://api.step.parts` catalog, downloads the manufacturer STEP file and
**imports it straight into the active document** — one call, no path argument:

```
download_step_part_to_doc("STS3215 servo", name="servo_left")
download_step_part_to_doc(part_id="stepper_motor_nema17_l0040_single_shaft")
download_step_part_to_doc("bearing 608zz", download=False, limit=5)  # search only
```

The download always lands in an **auto-generated temporary directory** — there is
no `out_dir`, no `filename` and no `overwrite`: a catalog part never lands in the
project folder. The published SHA-256 checksum of every download is verified
before the import, so a truncated or tampered file never enters the model.

With the default `download=true` the part is imported **as is** into the active
document in one transaction and used that way: a catalog part is never
re-modelled with GenCAD, only positioned, and no wrapper object is added around
it. Whatever the STEP file holds — one body or a whole assembly — the import is
handed over **exactly as the library produced it**, listed in `created`. Use
that imported object **as a whole** — never its individual bodies, faces or
other sub-elements — for `create_links_filled`, for positioning and for
measuring. The result merges the download metadata (`id`, `sha256`,
`checksumVerified`, `downloaded_to`) with the import report: the measured
envelope of the whole import (`size_mm`, `volume_mm3`, `solids`), the created
Labels (`created`) and `bounds_mm`. The mating values (bore/shaft diameter,
bolt-hole circle, flange pattern, mounting face) come from `measure_geometry` on
the imported subelements — those numbers are the **fixed constraints** for the
links designed around the part.

With `download=false` it only searches and returns `items`
(`id`/`name`/`standard`/`attributes`/`stepUrl`/`sha256`) — the document is left
untouched. Query tokens are ANDed, so start specific without adding every facet;
facets are `tags`, `categories`, `families`, `standards` (values ORed inside a
facet). Retry aliases for named actuators (`STS3215` / `ST3215` / `3215` /
`families=["feetech"]`) before reporting a miss. A miss counts **only** when the
API answered (`items: []`) — a network failure is reported as an error and is
inconclusive.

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
(`get_snapshot(object_name=<link>, subelement='<real_link>.<inner>.<feature>...<shape_object>.FaceN')`)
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
| **Assembly mode** | **not connected** | Assemble ONLY from the ready parts: the objects already in the document plus the library parts from `download_step_part_to_doc`. **All part-creation instructions are ignored**: no geometry is modelled, no `create_model`/`modify_model`, no code of your own. A missing part is reported to the user as a blocker. |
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
  `measure_geometry`. A drive and its transmission are **preferably housed inside
  the body** that carries them — protected, reached through the service opening
  and its lid — with only the **rotor** (or its transmission) coming out. A motor
  drives through its **rotor**, which attaches to the wheel; its **stator** — the
  side with the wire connector — is fastened to the **parent link** through its
  mounting holes.
- **Holes and cavities carry the transmission.** Every bore, hole, slot, pocket and
  cavity that receives a drive element — shaft, axle, gear, pinion, pulley, belt,
  coupling, bearing, lead screw, actuator — is designed with the measured diameter,
  depth and offset and is **checked twice**: a **targeted** snapshot of the
  hole/cavity itself (`get_snapshot(object_name=<link>,
  subelement='<real_link>.<inner>.<feature>...<shape_object>.FaceN')`, `EdgeN` for a bore rim) with
  `measure_geometry` for the diameter, depth, axis and clearance, **and one general
  snapshot from the angle that looks INTO the cavity**, proving the element is
  seated and free. A transmission element that **cannot be inserted** — wrong
  diameter, a blind pocket too shallow, an off-centre hole, a wall of the parent in
  the path — means the **part** is wrong: rework it with `modify_model` quoting the
  exact numbers, or `delete_objects` and `create_model` again.
- **Cavities are assembly-ready.** A body modelled around a cavity (housing,
  compartment, actuator bay, recess) is designed the way it is **built in the real
  world**: a large **service opening closed by a lid** — a cover, the **second half
  of the housing**, a removable wall or panel — exposes the whole interior at once,
  the mechanism is inserted, seated and fastened through it, and the lid is then
  bolted shut. A cavity reachable only through a narrow slot or a blind pocket is a
  defect even when every bore is correct: the part cannot be assembled. The lid and
  its screw bosses are ordered in the same `create_model` description as the body.
- **Fillets on ribs.** Ribs, gussets and bosses carry fillets — a radius at the rib
  root and at every rib-to-wall junction, a rounded or chamfered free edge. Sharp
  internal corners are a stress riser, are unmouldable/unmachinable and are a defect
  of the part; the GenCAD description gives the radii and the snapshot shows them.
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

**The path must be complete.** Write out EVERY object between the Real element
link and the shape — all intermediate links, parts and bodies, not just the
first and last segment. A link renumbers the sub-elements of the shape it links,
so a shortened path addresses a **different** face of the same part:

```
correct:  real_l_ST_3235M_20211119_A_ASM001_.ST_3235M_20211119_A_ASM002.Part__Feature012.Face14
wrong:    real_l_ST_3235M_20211119_A_ASM001_.Face14      (another face!)
```

Compose the path as `<Reference.prefix>` + the shape object from
`get_objects_info` + `.FaceN`, and confirm the element with `measure_geometry`
(its `center`, `surface_type`, `radius`) before using it for a snapshot or a
placement.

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
`get_snapshot(object_name=<link>, subelement='<real_link>.<inner>.<feature>...<shape_object>.FaceN')`
(`EdgeN`/`VertexN` work too), with **every intermediate object named** (see
above) — and the view is fitted to the owning object first, then the camera is
offset towards that sub-element by `gap_mm` (default **30 mm**, clamped
**30…100 mm**) and kept **outside** the contour. Other objects are hidden for the
capture and restored afterwards.

**Check every mount for coaxiality this way.** After a link carrying a seat for a
ready-made part is installed (wheel on its servo, bracket on its boss, bearing in
its housing), take a targeted snapshot of the seat with the part in it and confirm
with `measure_geometry` that the mating circles are concentric and the axes
collinear. A rim eccentric on one side, a gap on one side only or a boss flush on
one side only is a shifted seat: re-measure and rework the **seat** (GenCAD), do
not compensate by moving the link.

**Check every hole and cavity with the same pair of pictures.** A targeted view of
the hole proves the seat; a general view from the angle that looks **into** it
proves the element is really inserted — nothing sticking out of the housing, no
wall in the path, no cavity filled by another feature, no one-sided gap. A seat,
fastening or cavity seen in the **wrong place** on the general snapshot is fixed in
the model (`modify_model`) or deleted and recreated (`delete_objects` +
`create_model`) — never moved, hidden or compensated by shifting the link or
shrinking the element.

**Check every generated object for sketches hanging outside the body.** A sketch
is the profile of a feature: once the feature is consumed it leaves no geometry of
its own. A sketch whose outline sticks out of the solid — floating beside it,
crossing its silhouette or lying beyond the material it was meant to cut — proves
the object was **built incorrectly** (a `Pad`/`Pocket` never consumed it, it lost
its support after an edit, or the profile lies outside the body). It is a defect,
not decoration: the object requires **fixing** (GenCAD `modify_model` so that every
sketch is consumed and lies inside the body, or `delete_objects` +
`create_model`), never hiding the sketch or the body. Do not accept the link while
such a sketch is visible, and re-check with `doc_recompute()` — an unconsumed
sketch usually comes with a feature left in an `Invalid`/`Error` state. Look for it
on the isolated `isometric`/`top`/`front`/`side` snapshots of the link.

**Something missing from a picture is usually hidden**, not absent: a body or its
`Tip` may be hidden. Read `visibility` / `tip_visibility` from `get_objects_info`
and call `change_visibility(object_labels, visible=True)` before concluding the
geometry is wrong.

**Document health.** `doc_recompute()` returns the console errors of the
recompute plus the objects left in an Error/Invalid state (`Wire is not closed.`
and `Link broken!` are reported). Run it after every build step and
**mandatorily** after `move_objects_to_document` and after `delete_objects`: an
error names a broken object that must be **fixed, or deleted and recreated** —
never left in the document.

The source of truth is the `general_algorithm` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py): write
it as a TODO list and work through it in order; the sections below only add tool
reference detail. Read the topics in this order: **`approach_to_work` first** (the
working-mode announcement and the hard gates of the build), `general_algorithm`
second, the per-step topics next, `how_to_use_tools` as the per-tool reference and
`best_practices` last as the checklist. Every rule is stated ONCE, in the topic
named after the build step it belongs to, and only referenced from the others.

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
  run `download_step_part_to_doc(...)` — it searches the catalog, downloads the
  STEP of an exact or near-exact match into a temp directory and imports it into
  the active document in ONE call; use it **as is**, reject a primitive-envelope
  record, and record its catalog id, `size_mm` and interfaces in the plan. A miss
  counts only when the API answered.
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
  and lightening details named) → materialize the returned code with GenCAD's own
  insert-into-document step (`insert_into_active_document_code`) →
  `get_snapshot` (`isometric`, `top`, `front`, one side) → `modify_model` if
  needed (max **3** corrections per link) → move the part into the project
  document (`move_objects_to_document`), close the leftover GenCAD document.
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
| `set_material(object_names, material_card_path, density, card_name)` | Applies to **all** the given links/robots in one call. `.FCMat` path or material name, density from the card if omitted, or **density only** (no card needed — used directly for mass/inertia). `density` overrides the card. Links inherit the material of the robot. |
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
| `measure_geometry(ref1, ref2, mode)` | Exact measurement in **millimetres**. With `ref2`: `distance` (real minimum gap), `center_distance`, per-axis `delta`, `closest_points`. Without `ref2`: `radius`/`diameter`/`center`/`axis` of a circular edge or a cylindrical/spherical/toroidal/conical face. Full subelement paths or LCS only. Use it for every value that must be exact — never estimate from bounding boxes. |
| `check_overlap(parent, child)` | Deterministic boolean `overlap` (a shared face is not an overlap), plus per-axis AABB intervals and `min_distance`. Bounded: separate bounding boxes skip the boolean entirely, the intersection is computed on trimmed geometry and `min_distance` is `0` whenever the solids intersect (`duration_s` reports the cost, `boolean_skipped`/`min_distance_exact` say when a shortcut was used). |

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

`Cross::Sensor` objects (Gazebo sensors from `resources/sensors`) are hosted by
a `Cross::Link` **or** a `Cross::Joint` **only** — a `Cross::Robot` cannot host a
sensor. A sensor has **no position of its own**: it is oriented by
the parent joint of its element. Attach each sensor where it **belongs by meaning**
(camera on the head/end tool, lidar on the chassis, encoder on the wheel joint, IMU
on the base) — never the root link by default.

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
| `create_sensor(element, type, name)` | Sensor on a **link or a joint only** — a `Cross::Robot` cannot host a sensor. On a joint it needs no position; on a link it becomes a child sensor link already connected by a joint. It builds no kinematic structure — create the dedicated sensor link (`create_link` + `fixed` `create_joint`) first. |
| `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` | See above. Joint sensors are rejected; a horizontal lidar uses `set_placement_between` + a Z rotation. |

### Scene and snapshot

| Tool | Description |
|---|---|
| `list_scene_objects()` | JSON description of the scene (robots, links, joints, objects). |
| `get_objects_info(object_labels)` | Details for SEVERAL objects in one call, merged into `{objects: {...}, errors: {...}}`. Each entry has basic info, **`visibility`** and **`tip_visibility`** (`null` for objects without a tip such as links/joints), `Geometry` (global faces/vertices, `center_of_mass`, `surface_type`) and a `Reference` block with the exact `prefix` for subelement paths. An object or tip reported not visible will not appear in a snapshot. |
| `change_visibility(object_labels, visible, include_tip)` | Shows (or hides) several objects and, with `include_tip` (default `true`), also each build chain's `Tip` — a hidden tip keeps a body invisible in snapshots. Reports `previous_visibility`/`tip_previous_visibility` so the state can be restored. |
| `doc_recompute(document)` | Recomputes the active (or named) document and returns `{status, document, object_count, console_errors, problem_objects, duration_ms}`. `console_errors` are the error lines of the recompute (`Wire is not closed.`, `Link broken!`), `problem_objects` the objects/tips left in an Error/Invalid state. A reported object must be fixed, or deleted and recreated; never left in the document. |
| `measure_geometry(ref1, ref2, mode)` | See "Positioning and measurement". |
| `get_snapshot(width, height, format, object_name, view, isolate_object, subelement, gap_mm, only_robot_link, highlight_object, keep_visible_objects, hide_objects)` | 3D view as an MCP image block. `object_name` is resolved by **`Label` first, then `Name`**; a call with neither `object_name` nor `subelement` is **rejected**, because there is nothing to frame, isolate or highlight. **The camera is fitted to what is ON SCREEN:** to the **selection** when the capture isolated the target and nothing else is left visible, and to the **whole scene** when other objects stay visible - always the case in `highlight_object` mode and whenever `isolate_object=false` is passed. Fitting a small target alone while its neighbours stay visible puts the camera *inside* them, and their near faces are cut by the near clipping plane, so the picture looks as if those objects were only half drawn. `view` = camera side: `isometric` (default), `axonometric`, `top`, `bottom`, `front`, `rear`, `left`, `right` (aliases `iso`, `axo`, `back`, `side`, `default`); the framing is kept and only the viewpoint turns. **Use at least `isometric`, `top`, `front` and one side for every link and installation**, and both sides for symmetric parts. Sensor FOV zones are always hidden; a joint target hides the other joints unless `isolate_object=false` is passed (so `highlight_object` never hides them); a joint's axes are labelled `X`/`Y`/`Z`. Every visibility change is restored after the capture, also on failure. **Visibility:** `isolate_object` (default `true`) hides everything but the target and restores it afterwards, `false` keeps the whole scene (it is forced off in `highlight_object` mode); `keep_visible_objects` (list) names objects that must stay visible — their parents and children are kept too, and they are shown for the capture even if hidden, then restored; `hide_objects` (list) names objects to hide (never the target nor the keep list); both lists are honoured in every mode. **`highlight_object=True`** does not hide the scene — only the sensor FOV zones: the target is drawn the way FreeCAD draws a **hovered** object, but in **green** — a **translucent on-top copy of the WHOLE solid** in a flat saturated green, with its **edges** and **vertices** drawn inside that same node (`SoAnnotation`, appended last to the view's graph, so the depth test cannot hide it), so the part, its outline and its vertex marks all stay visible **through** the neighbours that overlap it. The object's **own appearance is never changed** — the selection overlay is not part of `saveImage()`'s render, so the copy alone is the highlight: it is built **before** the view is redrawn and removed afterwards, and the document keeps its colours. A frame that still comes out blank is reported as an error instead of being returned. The fit is chosen as described above, then `view` is applied. Use it to show a part mounted inside an assembly. **`only_robot_link=True`** accepts only the dynamic `App::Link` of a robot link (the link that carries the link's own placement); a body not linked by any robot link is refused with a hint. `false` (default) captures any object. **`subelement`** = the **complete** path `'<real_link>.<inner>.<feature>...<shape_object>.FaceN'` (`EdgeN`/`VertexN` too) — **every intermediate object written out, no level skipped** (see "The path must be complete" above) — makes a sub-element capture: the sub-element is **selected** in the 3D view (so it shows the selection outline, set to **3 px** for the shot and restored afterwards) and the camera is placed so the whole feature fits and fills **about 40 % of the image**; `gap_mm` (default **30 mm**, clamped **30…100 mm**) is the minimum stand-off, enlarged when the feature is bigger than the 40 % frame allows. Other objects are hidden during the capture and restored. |
| `download_step_part_to_doc(query, part_id, name, download, limit, page, tags, categories, families, standards, timeout)` | Searches the hosted `https://api.step.parts` catalog, downloads ONE STEP part and **imports it into the active document** in the same call. Query tokens are ANDed; facets (`tags`, `categories`, `families`, `standards`) are repeatable; `part_id` selects a known record (e.g. `"stepper_motor_nema17_l0040_single_shaft"`) and imports it immediately. The download path is **always generated** in a temp directory (no path argument) and the SHA-256 is verified. `download=false` returns `items`/`total`/`facets` only. A real call imports the part **exactly as the library produced it** — no wrapper object is added, and `name` only names the import transaction (default the file stem) — and returns the catalog info plus `downloaded_to` and the import result: `document`, `created`, `bounds_mm`, `size_mm`, `volume_mm3`, `solids`, `transaction`. Use the imported object **as a whole** — never its individual bodies — for `create_links_filled`, for positioning and for measuring. The part is used **as is**: never re-model a catalog part, only position it. The catalog has **no detailed wheels**: a `wheel` hit is a primitive disc — search the wheel's servo/motor and model the wheel with GenCAD. |
| `delete_objects(names)` | Deletes several objects (Labels preferred) in ONE transaction — the link loop drops a link's previous objects before corrected GenCAD code, and rejected parts are removed. **Content OWNED by them is deleted too** (`Group` — a body's sketch/pads/dress-ups, a container's children, elements inside a `Cross::Link`/`Robot` — plus `Origin` and its datums): `removeObject` deletes exactly ONE object, so a deleted body used to leave its feature chain parentless at the **construction-tree root**. Owned objects a surviving object still references are kept and reported in `kept` (clear it, e.g. `Link.Real = []`, then delete again). Returns `{success, document, deleted, cascade, kept, not_found}`. |
| `check_overlap(parent, child)` | See "Positioning and measurement". |

### Agent instructions

| Tool | Description |
|---|---|
| `instructions_to_work_with_tools(topic)` | Step-by-step agent instructions. Read all topics. Every rule is stated once, in the topic that owns it; the others reference it. Does not modify the document. |

### Holes, cavities and seats — the two-picture rule

The transmission is only as real as the holes that receive it. For every child of
the chain (step 6 of the general algorithm) and for every mount, capture **two**
pictures and never accept the part from a tool result alone:

| Picture | How | What it proves |
|---|---|---|
| **Targeted** on the hole/cavity | `get_snapshot(object_name=<link>, subelement='<real_link>.<inner>.<feature>...<shape_object>.FaceN')` + `measure_geometry` (`radius`/`diameter` on the cylindrical face or circular edge, `distance` to the bottom of a blind hole, `center`/`axis` for concentricity) | the seat exists, its size, depth and position are the measured ones, the clearance is right |
| **General** from the angle looking **INTO** the cavity | `get_snapshot(object_name=<link>, view='isometric'/'top'/'front'/'side')` from the side that opens onto the cavity | the shaft, gear, pulley, belt or coupling is really seated and free; no blocking wall, no cavity filled by another feature, no one-sided gap |

Verdicts — the **part** is at fault, not the placement:

- **cannot be inserted** (wrong diameter, blind pocket too shallow, hole
  off-centre, a wall in the path) → `modify_model` with the exact numbers
  ("the Ø6 axle does not enter the Ø5 bore", "the pocket is 4 mm deep and the hub
  is 12 mm"), or `delete_objects` and `create_model` again;
- **seat, fastening or cavity in the WRONG PLACE** on the general snapshot → the
  same: fix the model or delete and recreate it;
- **hole/pocket missing entirely** → the part is incomplete, send it back to
  GenCAD; in Assembly mode it is a reported blocker.

Never move the link, never shift the ready-made part, never shrink the element to
make a mismatched interface look right.

### Cavities are designed for assembly

A housing is modelled around a cavity, but the cavity has to be **filled in the
real physical world**. The mechanism inside it is inserted, seated and fastened by
a person with a tool, so every cavity gets a **service opening closed by a LID** —
a cover, the **second half of the housing**, a removable wall or panel — that covers
a **large zone** and exposes the whole interior at once. The parts go in through
that opening, are bolted down, and the lid is closed on screw bosses (with a
gasket or register land when it seals).

A cavity reachable only through a narrow slot, a blind pocket or not at all is a
**design defect even when every bore is correctly dimensioned** — the mechanism
cannot be assembled. The lid is ordered in the **same** `create_model` description
as the housing, so the two halves match and the bosses line up, and the check is a
general snapshot from the side the lid opens on: the cavity empty with the lid
removed, the parts seated, the lid closed.

**Ribs and fillets.** Ribs, gussets and bosses are modelled with **fillets**: a
radius at the rib root and at every rib-to-wall junction, a rounded or chamfered
free edge. Sharp internal corners are a stress riser, cannot be moulded or machined
cleanly and are a defect of the part. The GenCAD description prescribes the radius
(e.g. "rib 3 mm thick, R1.5 at the root, R1 on the free edge") and the snapshot has
to show the rounded transitions, not a bare sharp-edged blade.

### Tool descriptions are one-line summaries

Every tool carries a **summary of at most 20 words** — what it does, nothing more.
Everything a summary cannot hold (preconditions, the pitfall, the verdict fields
of the result) lives in the separate **`how_to_use_tools`** topic of
`instructions_to_work_with_tools`, so request it for any tool whose behaviour is
not obvious. It **is** part of `topic='all'` — `all` concatenates it right after
`general_algorithm`, so the full instruction set is the complete reference;
requesting the topic alone is still the cheaper way to re-read one tool. The parameter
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

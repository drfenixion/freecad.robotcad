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
every **actuator** of a movable joint is **found**, not designed. One call searches
the hosted `https://api.step.parts` catalog, downloads the manufacturer STEP file
and **imports it straight into the active document**:

```
download_step_part_to_doc("STS3215 servo", name="servo_left")
download_step_part_to_doc(part_id="stepper_motor_nema17_l0040_single_shaft")
download_step_part_to_doc("bearing 608zz", download=False, limit=5)  # search only
```

There is no path argument: the download always lands in an **auto-generated
temporary directory** and its published SHA-256 is verified before the import, so a
catalog part never lands in the project folder and a truncated or tampered file
never enters the model. With `download=false` the call only searches and returns
`items`/`total`/`facets`; the document is left untouched. Query tokens are ANDed,
facet values ORed.

The imported object is used **as is** — never re-modelled, never taken apart into
its individual bodies or faces. A composite library part imports as a **`Part`**
(`App::Part`) container holding the bodies of the real product: that container is
ONE INDIVISIBLE PRODUCT. Its inner objects belong to it — they are **never moved,
rotated, positioned or linked separately**, and no inner body ever becomes a robot
link of its own. The `Part` is installed as a whole and used as **exactly one
robot link** (`create_links_filled(robot, [<Part>])`). It is the **authority**
for the links designed around it: `measure_geometry` on its mounting faces, bores
and bolt patterns gives the FIXED constraints those seats are built from. The
library has **no detailed wheels** — search the wheel's servo/motor and model the
wheel itself.

The full procedure (search aliases, quality gate, seat measurement, the
targeted-snapshot coaxiality check) is the **`step_parts`** topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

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

### Originals stay hidden (`robot_parts_origins`)

`create_links_filled` hides every source it turns into a robot link and parks it in the
hidden `robot_parts` / `robot_parts_origins` group, so the original never covers the
assembly or appears twice in a snapshot. That happens automatically, so the normal build
changes nothing; only an explicit `change_visibility(..., visible=True)` on a source
leaves a copy covering the link being checked (a snapshot is not such a case — it restores
the visibility it found).

The full rule is stated once in the `create_robot` topic and checked in
`general_algorithm` Phase B step 13; the group is in the `other_objects` of
`list_scene_objects()`, and its contents are the `Group` list of
`get_objects_info(['robot_parts_origins'])`.

### Position of a part

Only the positioning tools decide the final position (`set_placement_between`,
`set_placement_between_sensor_link_and_parent`, `rotate_object`), verified with
`measure_geometry` and `check_overlap`. Where an object sits is irrelevant: never
reject or re-model a part for it, never ask GenCAD for coordinates — only for
shape, size and mounting interfaces.

### Five rules: mechanics, drives, clearance, dimensions, weight

- **Real mechanics.** Every movable joint is a buildable mechanism — shaft in a
  bearing, pin through clevis ears, rail + carriage, screw + nut, gear pair with
  matching module and centre distance. Mating sizes match (shaft/bore, pin/hole,
  rail/slot), the motion is free over its whole range and there is room for the
  actuator.
- **Actuators and force transmission.** Every **active** part is driven by a real
  actuator — a rotary servo/motor (+ gearbox) for a revolute/continuous joint, a
  linear actuator (screw + nut, belt, rack) for a prismatic one — whose real
  dimensions (envelope, shaft/bore, bolt pattern, mounting face, cable exit) are
  quoted from the catalog part. Torque/force must physically **reach** the link:
  shafts, gears, belts, pulleys, couplings, lead screws and bearings are part of
  the design. A drive is **housed inside the body** that carries it, reached
  through the service opening; the motor's **rotor** attaches to the wheel, its
  **stator** is fastened to the **parent link** through its mounting holes.
- **Holes and cavities carry the transmission.** Every bore, hole, slot, pocket and
  cavity that receives a drive element is designed with the measured diameter,
  depth and offset and is **checked twice** — a targeted snapshot of the seat with
  `measure_geometry`, plus one general snapshot from the angle that looks INTO the
  cavity. An element that cannot be inserted means the **part** is wrong; the
  detailed verdicts are in the `inspection` topic.
- **The body must be what was ordered.** GenCAD is an LLM writing a script, so it
  can return a part **without** the mounting holes, the drive cavities, the bolt
  pattern, the ribs or the lid it was asked for — and that part still recomputes
  cleanly and looks plausible. The `create_model` description is the acceptance
  list: every feature it named is compared point by point (count, diameter, depth,
  offset) and must be **visible** in a snapshot. A missing or misplaced feature is
  a defect exactly like a wrong size; the checklist is in the `inspection` topic.
- **Cavities are assembly-ready.** A housing gets a large **service opening closed
  by a lid** (a cover, the **second half of the housing**, a removable panel) that
  exposes the whole interior at once; a cavity reachable only through a narrow slot
  or not at all is a defect even when every bore is correct.
- **Fillets on ribs.** Ribs, gussets and bosses carry a radius at the root and at
  every rib-to-wall junction and a rounded or chamfered free edge; a sharp internal
  corner is a stress riser and a defect of the part.
- **No overlap with the parent link.** No part of a movable link may penetrate its
  parent over the whole joint range — `check_overlap` is a hard gate.
- **Functional dimensions.** Size matches purpose: wheels protrude **below** the
  chassis, a lens sits **outside** the body, a lidar scan plane is free, a foot
  reaches the ground, a gripper reaches its object.
- **Weight-optimised mechanics.** A link is a **part**, not a primitive: material
  only where it carries load (ribs, pockets, lightening holes, thin webs) plus
  every functional detail (tyre **tread**, gripper pad **texture**, bosses, bolt
  holes with clearance, bearing seats, chamfers, fillets).

A link next to a **ready-made part** takes its interfaces from the measured part —
bore/shaft diameter, bolt spacing, flange pattern, actuator envelope and cable exit
— reproduced as its **mounting seats** (the `step_parts` topic). If neither a
ready-made part nor the parts at hand can satisfy these rules, GenCAD reworks the
link (`modify_model`) — **Generation mode only**; in Assembly mode it is a blocker.
Never fake an interface with a flat face and never accept a robot that cannot stand
on its wheels, has no drive behind its movable links or is assembled from
primitives.

Subelement references are Name-based and must be **complete**:
`<real_link>.<inner_link_name>.<feature>.<subelement>`, e.g.
`real_l_chassis001_.chassis001.Box.Face3`, built from the `Reference.prefix` of
`get_objects_info([link])` plus `.FaceN`/`.VertexN`/`.EdgeN`. Take those names from
`Geometry` as reported: faces come in `Geometry.faces`, and each face lists its own
`vertices` — there is no separate top-level vertex list, so a vertex is found in the
face that uses it. The `name` of a face and of every vertex listed inside it is the
name **the object itself uses** (a face may list `Vertex60`, not `Vertex2`), so it is
usable in a reference unchanged and never has to be renumbered. A link renumbers the
sub-elements of the shape it links, so a shortened path addresses a **different**
face of the same part:

```
correct:  real_l_ST_3235M_20211119_A_ASM001_.ST_3235M_20211119_A_ASM002.Part__Feature012.Face14
wrong:    real_l_ST_3235M_20211119_A_ASM001_.Face14      (another face!)
```

A robot link (`l_...`) is never a reference. Confirm the element with
`measure_geometry` (`center`, `surface_type`, `radius`) before using it.

### Verify with snapshots

No link and no installation is accepted on a tool result alone: **look at it** —
`get_snapshot` from at least `isometric`, `top`, `front` and one `side`, both sides
for a part installed symmetrically, and a targeted sub-element view for every seat
and joint axis. **Visual proof is the only proof against a GenCAD mistake**: the
generator can drop a mounting hole, split a cavity, forget a rib or return a part
without the lid, and a clean `doc_recompute()` says nothing about it — so the body
is compared feature by feature with the description it was ordered with. The rules
that decide acceptance — the complete subelement path and `gap_mm`, seat coaxiality,
the two pictures of a hole or cavity, the description-versus-body comparison,
sketches hanging outside the body, a hidden `Tip`, `doc_recompute` health — are the
`inspection` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

A snapshot always shows a **finished part**, so a picture is proof of the geometry
and never of a display accident. The `Tip` of every body the target draws through is
made visible for the capture and restored afterwards — a body draws only through its
`Tip`, and a robot link is an `App::Link` with `ShowElement` enabled, which draws its
linked chain through that `Tip` and falls back to the **first** feature of the chain
when it is hidden (the "half-built chassis" look). An intermediate feature is never
made visible: it carries its own intermediate shape and would draw the inside of the
finished part. The expanded source of a link is not shown either, and the origin
planes, axes and points of a body are excluded, so no coloured datum triad and no
imported origin geometry can end up in the frame or inflate the fitted view. When the
target is a robot link, the camera is fitted to the `real_...` element's own scene
node rather than to the `Cross::Link` container, whose bounding box spans the whole
expanded source tree.

A snapshot also shows a **visible part**: a container is a gate, and a hidden
`App::Part`/`App::Link` draws none of its children however visible those children are.
So for the duration of the capture the whole chain of the target is shown — the target
itself, every object that draws it (the `real_...` link, the inner links, the imported
part tree) and every container that owns any of them — and the pre-capture state is
restored afterwards, also when the capture fails. The gate is not always *above* the
target: the elements a link is expanded to also live in the source part, so a hidden
source part (for example `RS02` in the path `real_l_RS001_.RS002.RS02.Face1`) hides the
drawing although every object named by the path reports `Visibility=True`. Missing that
gate made an isolated capture of a wheel come out blank and fail as "did not render a
complete frame".

For a sub-element capture the stand-off `gap_mm` is also the **zoom**. A 3D view in
orthographic projection (the default) renders the same picture from any camera
distance — only the view height sizes the frame — so a stand-off alone could not change
it and `gap_mm: 100` came out identical to `gap_mm: 30`. The view height is therefore
scaled by `gap_mm / 30`, where 30 is the gap at which the element's own size fills the
frame: the default `gap_mm` is 100, i.e. the feature with room around it (frame about
3.3x wider), `gap_mm: 30` is the tight close-up, and `gap_mm: 500` is the widest frame
the tool allows (about 17x), for locating the feature inside a larger assembly. The
clamped range is 30…500.

`gap_mm` applies to a **sub-element capture only**. An object capture (`subelement`
empty, target given by `object_name`) has no stand-off and ignores the parameter: its
framing is the fit itself — the whole scene when the neighbours stay visible, the
target's own scene node when it is isolated — so `gap_mm: 30` and `gap_mm: 500` produce
the same picture there. Do not use it to zoom an object; exclude or isolate the objects
around it instead.

The green highlight belongs to `highlight_object` alone, never to `subelement`: with
`highlight_object: false` a sub-element close-up photographs the feature in its own
colour, and only with `highlight_object: true` is the bright, half-transparent green
overlay painted on it.

### The build loop

The source of truth is the `general_algorithm` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py): write
it as a TODO list and work through it in order. Read the topics in this order:
**`approach_to_work` first** (the working-mode announcement and the hard gates),
`general_algorithm` second, the per-step topics next, `how_to_use_tools` as the
per-tool reference and `best_practices` last as the checklist. Every rule is stated
ONCE, in the topic named after the build step it belongs to, and the other topics
only reference it — so a step topic is read when that step is worked, not before.

Outline: **Step 0** plan the links (each with its neighbour interface, joint
mechanism, placement reference, mirroring risk, functional dimension and snapshot
set); **Phase 0** create the single project document; **Phase A** bring in the
ready-made parts, announce the working mode and design the missing links with
GenCAD one at a time; **Phase B** run the main algorithm. Keep the plan and the
per-link state in context and do not compress it on context compaction.

## Tools

Each row is a **summary**; the arguments, result fields and pitfalls are in the
**`how_to_use_tools`** topic of `instructions_to_work_with_tools`.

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
| `create_joint(robot, name, parent_link, child_link, type, lower, upper, effort, velocity)` | Joint between two links with type and limits. |
| `create_joints_filled(robot, link_labels_in_order, connect_type)` | Joints over links: `chain` consecutive, `spider` all to the hub. |

### Joints, materials, inertia

| Tool | Summary |
|---|---|
| `set_joint_values(robot, values)` | Degrees for revolute, millimetres for prismatic joints. |
| `set_material(object_names, material_card_path, density, card_name)` | Set the material or only the density; links inherit the robot material. |
| `calculate_mass_and_inertia(robot_or_link_labels)` | Mass, inertia and center of mass; needs material and shape. |

A joint rotates around its **local Z** (revolute/continuous) or translates along
it (prismatic); orient that Z by rotating the **joint**, never the link.

### Positioning and measurement

| Tool | Summary |
|---|---|
| `set_placement_between(target, ref1, ref2, move)` | Join the child reference onto the parent reference by centers. |
| `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` | Connect a sensor link to its parent and aim it along local X. |
| `set_placement_vision_mode(robot)` | Show only Real elements, hide Visual and Collision. |
| `rotate_object(object_name, axis, angle_deg)` | Rotate a joint `Origin`, link `MountedPlacement` or LCS. |
| `measure_geometry(ref1, ref2, mode)` | Exact distance between subelements, or a radius; output in mm. |
| `check_overlap(parent, child)` | Test whether two objects overlap; touching is not an overlap. |

**Overlap check** is mandatory per child, after its joint is oriented and before
collisions/materials; on failure mirror the child and re-check. **Sides** are
defined as seen from BEHIND the object, looking forward. Every installation is then
verified with snapshots (`inspection` topic).

### Collisions

| Tool | Summary |
|---|---|
| `create_collisions(link_or_robot, type)` | Collision shapes for several links/robots; default `copy` geometry. |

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

| Tool | Summary |
|---|---|
| `list_sensor_types()` | Available sensors, grouped by attachment element. |
| `create_sensor(element, type, name)` | Add a sensor to a link or joint; a link sensor needs its own link. |

### Scene and snapshot

| Tool | Summary |
|---|---|
| `list_scene_objects()` | JSON description of the scene. |
| `get_objects_info(object_labels)` | Details of several objects: groups, references, face geometry. |
| `change_visibility(object_labels, visible, include_tip)` | Show or hide objects and their build-chain `Tip`. |
| `doc_recompute(document)` | Recompute; return console errors and invalid objects to repair. |
| `get_snapshot(object_name, view, subelement, ...)` | Capture the target with its `Tip` visible, never a half-built chain or a link source. |
| `download_step_part_to_doc(query, part_id, name, download, ...)` | Search the step.parts catalog, download one part, import it (a composite `Part` is one link). |
| `delete_objects(names)` | Delete objects in one transaction, cascading to owned content. |

#### `isolate_object`: the target alone, or the whole assembly

`isolate_object` (default `true`) hides every unrelated object for the capture and
restores it afterwards — the target, the `Tip` the geometry lives in and every
container that **gates** it stay visible. `false` keeps the whole scene, and it also
makes **every `Cross::Link` in the document draw, together with the `Tip` of the body
behind it**.

That second half is not cosmetic. A `Cross::Link` is a container: it draws through the
`real_...` `App::Link` element objects in its `Group`, and those element links are
normally **hidden** in the document (only the link's `ShowReal` flag is on). Showing
just the target therefore produced a picture of the target plus whatever happened to be
visible already — e.g. a chassis captured without its four wheels, while a capture of
the wheel's shared **source** object did show them. For a non-isolated capture every
link is shown for the duration of the snapshot and hidden again afterwards, so the
frame really contains the assembled robot. `hide_objects` is applied after that and
still wins, so an explicit hide is honoured.

#### `hide_objects`: hide every drawing copy of a part

`hide_objects` takes object names or labels and removes them from the picture for the
duration of the capture; their previous visibility is restored afterwards, and a name in
`keep_visible_objects` or the capture target itself can never be hidden.

One part can be **drawn twice**, and hiding only one copy leaves the part on screen.
Naming any of those objects — the `Cross::Link`, its `real_...` element link, an
`App::Link` inside the tree, or the raw source object — hides the whole thing, because
the tool closes every copy:

- the object's own drawing and the `Tip` its geometry lives in;
- every element reached through `Group` (the expanded tree of a container);
- the `LinkedObject` of every link in that tree — the solid the link **aliases**, which
  is not in its `Group`. A link made relative by the workbench stores that reference as
  an `App::PropertyXLink`, a property type the generic link lookup does not enumerate, so
  it is read by name.

Concretely, the wheel of a chassis was drawn both by the source `WebHoles` (a `Part::Cut`
that draws itself) **and** by `WebHoles002` (an `App::Link`, no `Group` at all, reaching
the same geometry through `LinkedObject`). Hiding either name alone changed **nothing**;
only hiding both removed the wheel. `hide_objects: ["l_WebHoles001"]` now removes it on
its own, and a `keep_visible_objects` entry still survives.

Hiding a `PartDesign::Body` and hiding a `Cross::Link` therefore behave the same way: the
name identifies the part, and the tool finds every object that has to be switched off for
the part to disappear. It is not a per-object visibility toggle — use
`change_visibility` for that.

#### Strict versus lenient addressing: `only_robot_link`

`only_robot_link` is an **addressing** switch, not a framing one: it decides WHICH
geometry a reference is allowed to name. It applies to `get_snapshot` — both the
`subelement` path and the `object_name` target. `measure_geometry` and the
positioning tools have no such switch: they always resolve a reference on the object
the caller named.

| Value | Mode | What a reference may name |
|---|---|---|
| `true` | **strict** | Only geometry of the **dynamic** `Real` element of a robot link — the place the link actually sits — and the path MUST START at the link: the robot link (`l_wheel001.wheel001.Cylinder.Face2`, rewritten to its Real element `real_l_wheel001_`) or the Real element link itself (`real_l_wheel001_.wheel001.Cylinder.Face2`). Everything else is **refused** with an error naming the object. |
| `false` (default) | **lenient** | **Any** object in its own right: a `Part::Feature`, a body tip, an `App::Part` (its aggregated shape), a source body, an object inside a link tree — captured where that object itself sits. |

Why the strict mode refuses everything else. Two different cases, one reason:

- a source body is **shared** (four wheels from one `wheel` body), it is hidden, and it
  sits at the origin rather than at the link's placement — a picture of it "through" a
  link would be one of several links at a position that is not the link's, so the error
  names the candidate link names instead;
- an object **inside** the Real tree named without the link (the `App::Part` wrapper, a
  body, a bare `<feature>.FaceN`) is shared by every link filled from the same source,
  so the path never says WHICH link it means.

A strict path must also **stay on the link**: no level may be the object a link was
created from (its `LinkedObject`). `RS002 -> RS02` is such a hop — `RS02` is the original
`App::Part` the link `RS002` points to, shared by every link filled from it and sitting at
its own placement — so

- refused: `real_l_RS001_.RS002.RS02.Part__Feature.Face1` (goes through the original
  part),
- accepted: `real_l_RS001_.RS002.Part__Feature.Face1` (the link's own path).

FreeCAD could resolve through the source object — which is exactly why the check exists:
the picture and any measurement would then be of the original geometry, at the original
placement, not of the link. The error states this and gives the corrected path.

In strict mode the caller must therefore start at the robot link or at its Real element
link and never hop into the original object; naming the link is what makes the reference
unambiguous.

Typical uses:

- `only_robot_link: true` — "where is this face **on the assembled robot**", the
  picture and any measurement of a seat, bore or bolt pattern that actually matters
  mechanically;
- `only_robot_link: false` — "show me this part / this face of this part", e.g. a
  detail of the imported source geometry that may be linked by several links.

Do not use one mode to emulate the other: the strict mode is not a "stricter
parsing" of the same object, it selects a **different object** (the dynamic link
rather than the source). A reference that works in one mode may therefore legitimately
fail in the other — that is the check working, not a bug in the path.

### Agent instructions

| Tool | Summary |
|---|---|
| `instructions_to_work_with_tools(topic)` | Return the agent instructions; `topic='all'` returns every topic. |

### Holes, cavities and seats

The mandatory two-picture rule — a targeted snapshot of the seat plus one general
snapshot from the angle looking **INTO** the cavity, and the verdicts that follow
from them — is stated ONCE in the `inspection` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).
Cavity access, lid design, rib fillets and the **description-versus-body**
comparison (a generated part must contain every mounting hole and drive cavity that
was ordered) are there as well.

### Tool descriptions are one-line summaries

Every tool carries a **summary of at most 20 words** — what it does, nothing more.
Everything a summary cannot hold (preconditions, the pitfall, the verdict fields of
the result) lives in the separate **`how_to_use_tools`** topic of
`instructions_to_work_with_tools`, which `topic='all'` already includes (see the
reading order above); requesting that topic alone is the cheaper way to re-read one
tool. The
parameter schemas are trimmed the same way: the type, the format and the one caveat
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

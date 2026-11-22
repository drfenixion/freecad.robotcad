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
every **actuator** of a movable joint is **found**, not designed, and then
**chosen for its task** (drive rule below). One call searches the hosted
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

**A drive is chosen for its task, not for the search result.** A servo, motor,
gearmotor or linear actuator that fits mechanically can still be far too weak, so
before the neighbour link is designed:

1. compute the **duty** of that joint and write the number: rotary torque = load
   mass × lever arm + payload + moved weight (`calculate_mass_and_inertia`) +
   inertia × angular acceleration + friction; prismatic force = gravity + friction
   + acceleration;
2. apply a **safety factor** (1.5–2, more for shock loads) and compare it with the
   **rated** torque/force, never the stall figure;
3. check the **speed** at the working voltage through the reduction (otherwise take
   a gearmotor or add a reduction and recompute);
4. check the **envelope and interfaces** (shaft/key, flange, bolt pattern) against
   the neighbour and the housing that carries the drive;
5. check the **supply and control** (voltage/current, cable exit, controller);
6. **record** the catalog `id`, the rated figures, the demand, the factor and why
   that candidate won.

Compare candidates with `download=False` and import only the winner. An undersized
pick is a defect, and so is an oversized one that forces the link to grow; a
GenCAD-modelled motor is never passed off as a real one (Assembly mode: a blocker).
Search aliases, the quality gate, seat measurement, the targeted-snapshot
coaxiality check and the drive procedure itself are the **`step_parts`** topic of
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

`create_links_filled` hides every source it turns into a robot link and parks it in
the hidden `robot_parts_origins` group, so the original never covers the assembly
or appears twice in a snapshot. It is automatic: only an explicit
`change_visibility(..., visible=True)` on a source leaves a copy over the link. Rule
and check: `create_robot`, `general_algorithm` Phase B step 13. Find the group in
`other_objects` of `list_scene_objects()`.

### Position of a part

Only the positioning tools decide the final position (`set_placement_between`,
`set_placement_between_sensor_link_and_parent`, `rotate_object`), verified with
`measure_geometry` and `check_overlap`. Where an object sits is irrelevant: never
reject or re-model a part for it, never ask GenCAD for coordinates — only for
shape, size and mounting interfaces.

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

### Design rules: mechanics, drives, clearance, dimensions, weight

- **Real mechanics.** A movable joint is a buildable mechanism — shaft in a bearing,
  pin through clevis ears, rail + carriage, screw + nut, matched gear pair. Mating
  sizes match, the motion is free over its whole range and there is room for the drive.
- **Actuators and force transmission.** Every **active** link is driven by a real
  drive chosen for its task (above) and quoted from the catalog part — envelope,
  shaft/bore, bolt pattern, mounting face, cable exit. Torque/force must physically
  **reach** the link through shafts, gears, belts, pulleys, couplings, lead screws and
  bearings. The drive sits **inside the body** that carries it, behind the service
  opening: the **rotor** attaches to the driven link, the **stator** to the parent
  through its mounting holes.
- **Holes and cavities carry the transmission.** Every bore, slot, pocket and cavity
  that receives a drive element gets the measured diameter, depth and offset and is
  **checked twice** — a targeted snapshot with `measure_geometry` plus one general
  snapshot looking INTO the cavity. An element that cannot be inserted means the
  **part** is wrong (`inspection`).
- **The body must be what was ordered.** A generated part can come back without its
  holes, drive cavities, bolt pattern, ribs or lid and still recompute cleanly: the
  `create_model` description is the acceptance list (count, diameter, depth, offset,
  visible in a snapshot), a housing needs a service opening closed by a lid, and
  ribs/gussets carry a root radius. Checklist: `inspection`.
- **No overlap with the parent link.** No part of a movable link may penetrate its
  parent over the whole joint range — `check_overlap` is a hard gate.
- **Functional dimensions.** Size matches purpose: wheels **below** the chassis, a
  lens **outside** the body, a free lidar scan plane, a foot on the ground, gripper
  reach.
- **Weight-optimised mechanics.** A link is a **part**, not a primitive: material only
  where it carries load (ribs, pockets, lightening holes, thin webs) plus every
  functional detail (tyre **tread**, gripper pad **texture**, bosses, clearance bolt
  holes, bearing seats, chamfers, fillets).

A link next to a **ready-made part** takes its interfaces — bore/shaft, bolt spacing,
flange pattern, drive envelope, cable exit — from the measured part and reproduces
them as its **mounting seats** (`step_parts`). Where neither the library nor the
parts at hand satisfy these rules, GenCAD reworks the link (`modify_model`) —
**Generation mode only**, a blocker in Assembly mode. Never fake an interface with
a flat face, never accept a robot that cannot stand on its wheels, has no drive
behind a movable link or is made of primitives.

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

No link and no installation is accepted on a tool result alone: **look at it** —
`get_snapshot` from at least `isometric`, `top`, `front` and one `side`, both sides
for a symmetrically installed part, plus a targeted sub-element view of every seat
and joint axis. **Visual proof is the only proof against a GenCAD mistake**: the
generator can drop a hole, split a cavity, forget a rib or return a part without its
lid, and a clean `doc_recompute()` says nothing about it. The acceptance rules —
subelement paths, seat coaxiality, the two pictures of a hole, the
description-versus-body comparison, sketches outside the body, a hidden `Tip` — are
the `inspection` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py).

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
**`approach_to_work` first** (the working-mode announcement and the hard gates),
`general_algorithm` second, the per-step topics next, `how_to_use_tools` as the
per-tool reference and `best_practices` last as the checklist. Every rule is stated
ONCE, in the topic named after the build step it belongs to, and the other topics
only reference it — so a step topic is read when that step is worked, not before.

Outline: **Step 0** plan the links (each with its neighbour interface, joint
mechanism, **drive chosen for its task with its numbers**, placement reference,
mirroring risk, functional dimension and snapshot set); **Phase 0** create the
single project document; **Phase A** bring in the ready-made parts, announce the
working mode and design the missing links with GenCAD one at a time; **Phase B**
run the main algorithm. Keep the plan and the per-link state in context and do not
compress it on context compaction.

### Reporting after every call

The chat is the running log of the build, not only the final answer. After
**every** tool call post one short note built from what the tool returned or did:

- the object and label it created, the value it measured, the placement it made,
  and the verdict fields read first (`success`, `status`, `overlap`, `kept`,
  `not_found`, `warnings`);
- an error in the result, quoted, together with what will be fixed or retried —
  a failure is never swallowed and never silently retried;
- one such note for every important intermediate stage as well: the mode
  announced, the plan accepted, a part found and accepted, a link positioned, a
  gate passed or failed, an original hidden again.

The rule is stated in the `general_algorithm` topic (REPORTING block) and is
part of the `best_practices` checklist.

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

A joint rotates around its **local Z** (revolute/continuous) or translates along it
(prismatic); orient that Z by rotating the **joint**, never the link — the link is
rotated only to correct its **own body** (see "Correcting the body of a link
separately from its joint"). Every movable joint carries a drive chosen for its task,
mounted on measured seats with the force reaching the link: the `joints` topic. Mass
and inertia are read from real material and shape, and the robot drive demand is
computed from them: the `materials` topic.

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
| `create_object(code)` | Run FreeCAD Python that **creates** objects; one transaction, aborts when nothing is added. |
| `modify_object(code)` | Run FreeCAD Python that **changes** existing objects; one transaction, aborts when an object is added. |
| `delete_objects(names)` | Delete objects in one transaction, cascading to owned content. |

#### `create_object` / `modify_object`: direct modelling code

Both take `code`, run it **unchanged** in ONE transaction on the active document
(`doc` is bound to it, `App`/`FreeCAD`, `Gui`/`FreeCADGui`, `Part`, `Sketcher` and
`math` are in scope) and never raise: the outcome is always a JSON object.

- Success: `{success: true, status: "executed", action, document, transaction,
  object_count, created, tips_made_visible, message, console_output}`. Read
  `created` / `message` to confirm what happened.
- Failure: `{success: false, error, traceback, console_output}` and the transaction is
  **rolled back** — read `error`/`traceback`, fix the script and call again, then
  `doc_recompute()`.

They are NOT interchangeable: `create_object` aborts when the code adds no object,
`modify_object` aborts when it adds one, so a wrongly-scoped call leaves the document
untouched. Build the geometry with the dedicated tools when one exists; use these only
for what no dedicated tool covers.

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
comparison (a generated part must contain every hole and drive cavity that was
ordered).

### Tool descriptions are one-line summaries

Every tool carries a **summary of at most 20 words** — what it does, nothing more.
The rest (preconditions, pitfalls, result fields) lives in the **`how_to_use_tools`**
topic, which `topic='all'` already includes; requesting it alone is the cheaper way
to re-read one tool. Schemas are trimmed the same way: type, format and the one
caveat that changes how a value is chosen.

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

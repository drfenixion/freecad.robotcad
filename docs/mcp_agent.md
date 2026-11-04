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

### Optional second server: GenCAD MCP

RobotCAD builds the robot; it does **not** design the parts. New links (parts)
come from the **GenCAD** workbench, which exposes its own MCP server
(`create_model`, `modify_model`, `list_documents`) — start it from its own
toolbar/dialog and register it under a second name (`"gencad"`). RobotCAD's
`general_algorithm` starts by checking whether that server is connected: without
it the model can only be assembled from the parts already in the document.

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

### Three rules: mechanics, dimensions, weight

- **Real mechanics.** Every movable joint is a buildable mechanism — shaft in a
  bearing, pin through clevis ears, rail + carriage, screw + nut, gear pair with
  matching module and centre distance. Two flat faces are not a joint: mating
  sizes match (shaft/bore, pin/hole, rail/slot), the motion is free over its full
  range and there is room for the actuator.
- **Functional dimensions.** Size matches purpose: wheels protrude **below** the
  chassis, a lens sits **outside** the body, a lidar scan plane is free, a foot
  reaches the ground, a gripper reaches its object. Fix the attachment point
  first, the geometry with GenCAD second.
- **Weight-optimised mechanics.** A link is a **part**, not a primitive: material
  only where it carries load (ribs, pockets, lightening holes, thin webs) plus
  every functional detail (tyre **tread**, gripper pad **texture**, bosses, bolt
  holes with clearance, bearing seats, chamfers, fillets). A bare primitive is a
  placeholder and must be reworked.

If the parts at hand cannot satisfy them, GenCAD generates or reworks the link
(`modify_model`) and the Phase A link loop is re-run. Never fake an interface with
a flat face, never accept a robot that cannot stand on its wheels or is assembled
from primitives.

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
images are expected; a wheel hub facing outwards on one side is a defect even when
`check_overlap` passes, fix with `rotate_object(<link>, 'x', 180)` and re-check.

The source of truth is the `general_algorithm` topic of
[`instructions_to_work_with_tools`](../freecad/cross/mcp/tools_registry.py): write
it as a TODO list and work through it in order; the sections below only add tool
reference detail.

- **Step 0 — plan.** Split the robot into **links**: every link is its own TODO
  item, each recording its type (moving/fixed), purpose and size, its
  **connection with the nearest neighbouring link** (mating interface and sizes,
  joint type, mechanism, motion clearance), the placement reference, the
  mirroring risk, the functional dimension, the weight-optimised design and the
  snapshot set. A joint without a mechanism, a size contradicting the purpose or
  a link planned as a primitive is a planning error.
- **Phase 0 — the project document.** Create/activate the single project document;
  everything moves there and every other document is closed.
- **Phase A — links (parts) availability.** Check the **GenCAD MCP** connection
  first: without it say so and assemble from the parts already in the document.
  With it, bring **one link at a time** to its target shape: `create_model` (one
  call per link, part in a `Std_Part`, mounting interfaces for the neighbouring
  link and lightening details named) →
  [`create_objects_by_code`](../freecad/cross/mcp/tools_registry.py) →
  `get_snapshot` (`isometric`, `top`, `front`, one side) → `modify_model` if
  needed (max **3** corrections per link) → move the part into the project
  document, close the leftover GenCAD document.
- **Phase B — the main algorithm**, picking up the links of Phase A.

Keep the plan and the per-link state in context and **do not compress it** on
context compaction — it is the working memory of the algorithm. No separate
verification tool exists: judge visually from the snapshots.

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
defined as seen from BEHIND the object, looking along its forward direction.

**Snapshot check** is mandatory too, and it is the only real verification: after
the overlap check, capture the child from at least `isometric`, `top`, `front`
and one side, and for parts installed symmetrically on both sides of a parent
(wheels, arms, sensor pods) capture **each side separately** and compare them —
they must be mirror images, with the correct face turned towards the chassis.
A tool result never proves that a part is installed the right way round.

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

**One link per sensor.** Every sensor must have its OWN link, because the
orientation of its field of view is set through the **parent joint of that
link**: two sensors sharing one link can never be aimed independently. Never put
a camera and a lidar on the same link, and never attach a sensor to a link that
also carries a functional part (a wheel, an arm segment, a gripper). A sensor
link carries nothing but its sensor. If no sensor link exists, **create it**:
`create_link(robot, '<sensor link>')`, a `fixed` `create_joint` to the parent,
then `create_sensor` — one extra link per sensor is expected and normal. A joint
sensor (`force_torque`, ...) is the exception — it needs no link and no position.

**Nothing in front of a sensor.** No link, bracket, cable guide, housing or
other sensor may stand in the field of view. Check the free space in the look
direction with `get_snapshot` and `check_overlap`, and check **all around** for a
360° lidar (including above and below the scan plane). A camera lens must
protrude from the body, not sit flush with or behind a face. If something
obstructs the view, move the sensor link or the obstructing part; if the geometry
itself is in the way, rework the part with GenCAD.

Choose the set (mutually exclusive, in this order):

1. What the user asked for.
2. Sensors already present in the source objects.
3. The **default set**: RGB-D camera (`rgbd_camera`) looking FORWARD plus a 360°
   lidar (`gpu_lidar`) on the chassis, and an RGB-D camera on the manipulator's
   end link aimed at the end tool (skip if no manipulator; no chassis → put them
   on the base link).

**Frame check (X = look, Y = left, Z = up)** — mandatory. Verify the sensor's
parent joint by the `X`/`Y`/`Z` letters next to the arrows of
`get_snapshot('<joint>')`: X = look direction; Z = up **relative to the parent
part**; Y = the frame's LEFT seen from behind (a wrong Y means the frame is
rolled). Correct by rotating the **parent joint**: X tilts (sets Z up), Z spins
(aims the sensor or lidar sector), Y rolls (sets Y left; 180° about Y if the
sensor looks the opposite way).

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
| `get_objects_info(object_labels)` | Details for SEVERAL objects in one call (list of Labels), merged into `{objects: {...}, errors: {...}}`. Each entry has basic info plus `Geometry` (global faces/vertices, `center_of_mass`, `surface_type`) and a `Reference` block with the exact `prefix` for subelement paths. |
| `measure_geometry(ref1, ref2, mode)` | See "Positioning and measurement". |
| `get_snapshot(width, height, format, object_name, view, isolate)` | 3D view as an MCP image block. `object_name` (a joint, a link or a part) is resolved by **`Label` first, then `Name`** (pass a `Name` when the Label is ambiguous: the error lists the candidates); it is selected and the view fitted onto it so it fills the frame; empty = whole scene. `view` = camera side: `isometric` (default), `axonometric`, `top`, `bottom`, `front`, `rear`, `left`, `right` (aliases `iso`, `axo`, `back`, `side`, `default`) — call it once per side; the framing is kept and only the viewpoint turns. **Use at least `isometric`, `top`, `front` and one side for every link and every installation**, and both sides for parts installed symmetrically (wheels, arms, sensor pods). `isolate` (default `true`) makes the capture **targeted**: with `object_name` set, every unrelated object is hidden so only the part under inspection is visible, and the previous visibility is restored right after (the target's children *and* parents stay visible, so a container part is not cut in half); `false` keeps the whole scene. Sensor field-of-view zones are hidden and a joint target also hides every other joint (all restored after), waiting one second. A joint's axes are labelled `X`/`Y`/`Z`. |
| `create_objects_by_code(code, name)` | Runs FreeCAD Python code produced by **GenCAD** in the **active document**, inside one undo transaction (aborted on error), and returns `{success, document, created, console_output, transaction}` (`created` = Name/Label/Type/Placement of the new objects). **For GenCAD code only** (the `insert_into_active_document_code` of `create_model`/`modify_model`), **never** for code the agent wrote itself. |
| `delete_objects(names)` | Deletes several objects (Labels preferred, Names accepted) in ONE transaction. Used by the link loop to drop a link's previous objects before re-running corrected GenCAD code, and to remove a rejected part. Returns `{deleted, not_found, document}`. |
| `check_overlap(parent, child)` | See "Positioning and measurement". |

### Agent instructions

| Tool | Description |
|---|---|
| `instructions_to_work_with_tools(topic)` | Step-by-step agent instructions. `topic`: `all` (default) or one of `general_algorithm` (source of truth), `create_robot`, `positioning`, `joints`, `collisions`, `materials`, `controllers`, `sensors`, `inspection`, `best_practices`. Does not modify the document. |

## Long-running calls and timeouts

`create_model` / `modify_model` on the **GenCAD** server are slow by nature: the
LLM is asked for a script, FreeCAD executes it, and failures are retried with
LLM-driven fixes (up to `max_retries_of_fix_script`, default 5). One call
regularly takes several minutes, longer with a reasoning model or on a cold
start (the documentation index — RAG — is built once per process).

A call that exceeds the **client's** JSON-RPC request timeout is aborted by the
agent, not by FreeCAD, and is reported as:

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

Practical consequences when calling these tools:

- progress notifications arrive every ~10 s, including a "still running,
  Ns elapsed" heartbeat, so a long call is distinguishable from a hung one;
- at 80 % of the budget the server emits a warning naming the setting to raise;
- if the client aborts anyway, the worker keeps running: the generated document
  is left open in FreeCAD and the script is written to
  `cadomatic/generated/mcp_<id>_script.py`, so the work is recoverable from the
  FreeCAD console.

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

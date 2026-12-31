# RobotCAD — Release v12.11.1

**Date:** 2026-12-06

## Fixes

- Fixed the **process abort (`terminate called after throwing an instance of 'Py::RuntimeError'`) when an MCP tool was called on FreeCAD 26.3+**: the bridge decided whether it was already on the main thread by calling `FreeCADGui.getMainWindow()` and comparing its `QThread`, but FreeCAD 26.3+ rejects that GUI API outside the main thread and raises an uncaught `Py::RuntimeError` that kills the whole process instead of returning an error to the agent. The main thread is now identified with `QCoreApplication.instance().thread()` — safe to call from **any** thread — and, when the module is imported on the main thread, with a `threading.get_ident()` recorded at import (`_MAIN_THREAD_ID`), which is immune to PySide wrapper-identity quirks and works on both FreeCAD 1.1.x and 26.x. The comparison uses `==` on the `QThread` (the underlying C++ object) rather than `is`, so it also holds when PySide hands out distinct Python wrappers for the same thread. `_ensure_invoker()` additionally hands the invoker over to the main thread with `moveToThread()` when it was created on a worker thread, so the queued signal is still delivered on the GUI thread ([`freecad/cross/mcp/main_thread.py`](freecad/cross/mcp/main_thread.py)).
- Documented the **threading model of the MCP bridge** in the agent instructions: every tool call is marshalled onto the main GUI thread through a queued Qt signal, and the main thread is resolved through `QCoreApplication` and never through `FreeCADGui.getMainWindow()`, with the FreeCAD 26.3+ abort explained ([`docs/mcp_agent.md`](docs/mcp_agent.md)).

---

### Commits

- `5deb5f4` — fix FreeCAD v26-3 crash in MCP tool call

---

# RobotCAD — Release v12.11.0

**Date:** 2026-12-05

## New features

### MCP tools

- **Document management** — `list_documents`, `create_document`, `set_active_document`, `close_document` and `move_objects_to_document` let an agent work with several documents in one session, switch the active one, move ready-made parts between documents and close a scratch document without guessing which document a call landed in. `move_objects_to_document` repairs the parts it moves — dependencies are carried over together with the objects and the construction tree is rebuilt, so a moved part does not come back as a broken link chain ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Modelling tools** — `create_object` / `modify_object` are the single modelling path: the agent runs FreeCAD Python in one transaction on the active document, so a part that neither the document nor the ready-made catalogue supplies is built (and later repaired) by code instead of a generated model. The agent instructions describe **three part origins** — objects already in the document, the step.parts library, then `create_object`/`modify_object` — with an unprovidable part reported as a blocker. A composite link is built as ONE `PartDesign::Body` (or `Part::Feature`) per component collected in ONE `Std_Part` (`App::Part`) container that becomes the link, never fused into a single solid, and a separate body is modelled only where the function demands it — a lid/cover/hatch, a transmission element, a bolted mount/bracket/pedestal, a fastener, a purchased component or an electronics board — while bosses, ribs, pockets, walls, holes and chamfers stay in the body of their link ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Read-only inspection tool** — `get_objects_info_via_api` runs FreeCAD Python **inspection** code in the active document and returns the FreeCAD console output plus whatever the script `print`s in `console_output`. The script runs inside its own transaction, **committed** when it changed nothing and **aborted** when it did, so a call that creates, edits or deletes objects leaves no trace (`discarded`/`edited`/`removed` list the created, modified and deleted objects, `warning` confirms the rollback, and only the printed output survives); an exception returns `{success: false, error, traceback, console_output}`. It is registered unstructured (its success and error dicts differ in shape) in `_NO_STRUCTURED_OUTPUT_TOOLS` and `server._UNSTRUCTURED_TOOLS`. Because the snippet runs synchronously in the GUI thread, the docstring, the tool schema and the instructions warn that heavy code freezes FreeCAD, and a **forbidden-fragment guard** scans the `code` argument **before** it runs: a snippet containing `.isInside`, `.common(` or `.distToShape(` is rejected with `{success: false, error, forbidden_fragment, recommendation}` and nothing is executed. `distToShape` compares **every face pair** of the two shapes, so its cost grows with the **product** of the face counts and it freezes FreeCAD on a detailed part; the `recommendation` points at a direct comparison against the `obj.Shape.BoundBox` coordinates (`bb.XMin`/`bb.XMax`, `bb.YMin`/`bb.YMax`, `bb.ZMin`/`bb.ZMax`) to test a point or to test whether two envelopes are apart, and the advice for `.isInside` and `.common(` was rewritten to the same cheap alternative. The forbidden list lives in `_FORBIDDEN_CODE_FRAGMENTS` and is matched by `_find_forbidden_fragment` through `_fragment_pattern`, which tolerates spaces and line continuations around the dot and keeps a trailing call parenthesis as a whitespace-tolerant suffix (so `obj.Shape.common(x)` and `obj.Shape . common (x)` both match), so more fragments can be added in one place ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`freecad/cross/mcp/server.py`](freecad/cross/mcp/server.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Part catalogue** — `download_step_part_to_doc` searches the ready-made part catalogue, downloads the picked STEP file and imports it into the active document as a single link in one call, so an agent can build a robot from real vendor geometry (motors, gearboxes, wheels, sensors) instead of modelling primitives. The import is used **as is**, but when the STEP file names its objects with a random string (`Part__Feature001`, `SOLID_2`, `Body.1`) the imported object is **renamed** with `modify_object` to a proper name that carries the **object's name taken from the catalogue description** plus its **type** (`STS3215 servo`, `NEMA17 stepper motor`, `608ZZ bearing`, `M3x12 SHCS screw`, `Raspberry Pi 4 SBC board`), so the construction tree, the BOM and every later reference speak about a real part instead of a generated identifier ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Scene tools** — `change_visibility` and `doc_recompute` let the agent hide/show objects to keep a scene readable and force a recompute when it has touched the tree, instead of relying on side effects of another call. `delete_objects` deletes in one transaction with an **ownership cascade**: the internal structure elements a body owns (`Group`, `Origin`, `OriginFeatures`) are deleted with it, while `Real`/`Visual`/`Collision` links and any object referenced from elsewhere are deliberately left alone, so no leftover empty groups stay in the construction tree after a deletion ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py)).
- **`get_snapshot` reworked into a targeted capture** — a target is now mandatory: either `object_name` (a Label or Name) or `subelement` (a full `"<real_link>.<inner_link>...<shape>.<FaceN>"` path), and a capture of the whole scene without a target raises a `ValueError` explaining what to pass. The new parameters are `isolate_object` (default `True`, shows only the chain the target draws through), `keep_visible_objects` and `hide_objects` (hide every drawing copy of a part, e.g. all visual instances of a wheel), `highlight_object` (draws an overlay outline so the part under discussion is unmistakable), `only_robot_link` (strict addressing: the path must name a link of the robot chain, and a stray drawing copy or an unrelated object is rejected with a hint instead of being silently captured, while lenient mode still accepts any object) and `gap_mm` (close-up zoom, clamped to 30–500 mm, `30` the tight close-up and `100` the default). `subelement` focuses the camera on one face or edge of a placed shape, so a hole, a seat or a clearance is verified without a full-part screenshot ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`set_robot_visible`** — the display state of a finished robot: it shows every **link and joint**, and for each link it walks only the element chains the link is currently set to display (`ShowReal`/`ShowVisual`/`ShowCollision`, Real and Collision by default), following the `real_`/`visual_`/`collision_` `App::Link`s and the `Tip` of every body they resolve while never showing the `LinkedObject` source (the link already draws it at the link's own placement). The level of detail a link has switched off is actively closed, and `hide_other_objects` (default `true`) hides only the **top-level** objects of the document outside the robot — never descending into their trees, so a hidden container comes back intact when it is shown again. Two folders are always-visible exceptions: **`WiringHarnesses`** and **`fasteners`**, whose containers and every object that draws inside them stay visible with the robot; the result reports `wiring_harnesses`/`harness_objects` and `fasteners`/`fastener_objects`, while `tmp` is deliberately hidden like any other unused object. The private mechanism is shared instead of duplicated: `_find_named_groups(doc, names)` resolves a container by Name or Label, `_find_wiring_harness_groups` and `_find_fastener_groups` are thin wrappers over it, and `_group_display_objects` is one walk that skips origin objects, resolves `Tip`s and never returns a `LinkedObject` source. The general algorithm makes it the last call before a robot is reported finished ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`set_material` can set a density alone** — `density` may be passed without a material card, in which case the card is dropped and only `MaterialDensity` is stored. The mass and inertia calculation uses that density directly, so an agent can weigh an imported STEP part whose material is unknown ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/freecad_utils.py`](freecad/cross/freecad_utils.py), [`freecad/cross/link_proxy.py`](freecad/cross/link_proxy.py), [`freecad/cross/robot_proxy.py`](freecad/cross/robot_proxy.py)).
- **Hot reload of edited MCP tools** — an mtime watcher thread (0.5 s poll) re-executes [`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py) and copies the new code, defaults and docstring into the already registered tool functions, so a changed tool takes effect **without restarting FreeCAD**. Tool schemas are rebuilt through the SDK's own `func_metadata` factory, so the arguments the agent sees match the new signature ([`freecad/cross/mcp/server.py`](freecad/cross/mcp/server.py)).

### Agent instructions

- **The agent instructions were split into topics** — `approach_to_work`, `general_algorithm`, `step_parts`, `actuators`, `mechanical_design`, `electronics`, `create_robot`, `positioning`, `joints`, `collisions`, `materials`, `controllers`, `sensors`, `inspection`, `tools_descriptions` and `best_practices` — and `instructions_to_work_with_tools` returns only the requested topic (or all of them in a fixed order), which keeps the context an agent must hold bounded while still allowing a full read. The per-tool reference topic `how_to_use_tools` was renamed to **`tools_descriptions`** (its schema enum value, its position in the reading order and every in-text cross-reference), tool descriptions were compressed to **≤20-word one-line summaries** with the preconditions, pitfalls and result fields moved into that topic, and the whole text was compacted by **18 % in characters and 20 % in words** (66843 → 54897 characters, 10077 → 8089 words) without dropping a rule: every rule is stated once in the topic that owns it and only referenced from elsewhere as `[topic]`, a `rotate_object` bullet duplicated verbatim in `positioning` and the per-tool reference was removed, and the `max_internal_geometry_items` schema description was aligned with the code ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`robot_design` topic** — a robot is a **tree of links joined by joints**, and **a robot link is a REFERENCE to an original object with its OWN position**: the link does not copy the geometry, it points at the source body and carries its own placement, and that placement is the 3D model of the robot. The position of a link is **cumulative** — the `Origin` of every parent joint on the way up the tree times the link's own `MountedPlacement` — so editing one value moves the whole subtree, and positions are set on the robot's **links and joints, never on the source objects**, which keep an unrelated position, are only the geometry sample the link draws and are hidden in the 3D view. Wired into `_INSTRUCTIONS_BY_TOPIC`, the `topic='all'` reading order and the schema enum, cross-referenced from `create_robot`, `positioning`, `joints`, Phase-B step 3, `tools_descriptions` and `best_practices` ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`mechanical_design` topic** — a robot is an assembly, so every two assembled parts — and above all an **actuator and the objects it is mounted on and drives** — need a DESIGNED mounting built into the geometry: a stator seat (mounting face + boss/spigot + measured bolt pattern + clearance holes) on the carrying link, a rotor interface (coaxial bore/hub/flange + torque feature + axial retention) on the driven link, and a mating face, bolt pattern, locating feature and load-carrying flange for every other part pair; fasteners are real parts with modelled holes. Wired into `_INSTRUCTIONS_BY_TOPIC`, the reading order and the schema enum, referenced from `actuators`, the first hard gate and `best_practices` ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`electronics` topic** — the control boards of a robot are chosen **from the hardware that is actually installed**: a driver/controller board per actuator bus (a serial-bus servo driver, a motor driver or ESC, a stepper driver), a host/SBC board, the IMU board and a power distribution board with its battery connector, fuses and regulators, plus the matching connectors and cable exits — each found with `download_step_part_to_doc` and used **as is**, with its real outline, hole pattern and connector positions, and its supply voltage, channel count and bus checked against the devices with a margin. A robot whose joints and sensors have no board to drive or read them is a DEFECT of the design. Two HARD RULES follow: **every board lives INSIDE a housing** (the main hull, a dedicated electronics box or the link that carries it, behind a service opening or a lid, on a flat area with standoffs whose holes match the board's own hole pattern, with plug clearance and a cable passage, never bolted bare to the outside of a link), and **the camera is a ready-made MODULE enclosed in a protective cover** whose only opening is a real lens opening centred on the measured optical axis, coaxial with the lens, with nothing in front of it. Wired into `_INSTRUCTIONS_BY_TOPIC`, the reading order and the schema enum, and referenced from hard gates 2 and 6, the Phase-0 plan, Phase B step 8, `step_parts`, `controllers`, `sensors` and `best_practices` ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`actuators` topic** — choosing an actuator is part of the robot design, so each movable joint gets an actuator selected for its task, its **seats and fasteners** are designed into the neighbouring links and a **transmission** (gears, belt, lead screw, coupling) is designed when the actuator cannot reach the axis ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Reference-path rule for the Set Placement tools** — `set_placement_between` and `set_placement_between_sensor_link_and_parent` read a FreeCAD selection and return a bare `False` when it cannot be used, so a path that resolved to the WRONG element fails exactly like a wrong selection order. The error now states the format rule and two working examples: a reference must be an LCS or a face/edge/vertex of the **Real** element of a robot link, written `<real_link>.<inner_link_name>.<feature>.<subelement>` with **every level of the tree spelled out** (`real_l_chassis001_.chassis001.Box.Face3`, or the deeply nested `real_l_servo001_.servo002.servo_asm.mount_asm.part001.Part__Feature001.Face138`). Three variants can never work — a **shortened path** (a link renumbers the subelements of the shape it links, so the shortened path names a DIFFERENT face), a **path that stops on a container** (`App::Part`, `App::Link` and `PartDesign::Body` own no faces) and a **path that hops into the `LinkedObject` source** (the original part shared by every link filled from it) — and the paths are copied from `Reference{real_link, inner_link, feature, prefix, example}` of `get_objects_info` instead of being written by hand. The rule is stated in the `positioning` topic, the `tools_descriptions` reference and the agent documentation ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Reporting after every tool call** — the `general_algorithm` topic gained a `REPORTING` block: a short chat note after EVERY tool call built from the returned data (created object and Label, measured value, placement, the verdict fields `success`/`status`/`overlap`/`kept`/`not_found`/`warnings`), an error from the result quoted together with the intended fix, never swallowed and never silently retried, and the same kind of note for every important intermediate stage (part provenance announced, plan accepted, part found and accepted, link positioned, gate passed or failed, source hidden again). Created and modified objects must be verified with a `get_snapshot` of every label returned in `created` (and of the target of a `modify_object`) from `front`, `top` and `left` in the very next call, before anything is built on top of it. The rule is announced in `approach_to_work`, repeated in the result conventions of `tools_descriptions`, added to the `best_practices` checklist and described in the agent documentation ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).

### Design rules

- **Housings and enclosures** — a body that encloses anything (boards, a battery, an actuator, a gearbox, a sensor, a camera) is never a closed one-piece shell: it comes apart into at least **two separate parts** (base/body + lid, cover, hatch or side panel) so the interior is reachable with the robot assembled, and the parts carry **coaxial fastening holes** (clearance in the crossed part, thread/pilot/insert in the receiving part, one per fastener on the same measured pitch). Every box holding boards, a battery or other internals is a real enclosure with a **removable lid on standard screws** seated on a land or rabbet, located by a register or spigot, with a **clear opening sized from the content** (the tallest component, its connectors and the plug's bend radius, the battery) and proven with `measure_geometry` plus a lid-off snapshot. A housing is **never modelled before its content**: every component it must hold is imported and **measured**, its X/Y layout, Z stack and connector faces are planned, and the walls are built around that plan. A **multi-layer interior is allowed but every layer is its own separable object** (deck, shelf, tray or carrier plate, each its own body inside the link's `Std_Part`, held by standard screws into the level below with the heads reachable), **at least 5 mm** separates neighbouring electronic components (connectors and plugs included), and **no two bodies may interpenetrate — ready-made components included** — every neighbour pair proven with `check_overlap` plus a `get_snapshot` showing **both** bodies, and on an intersection only the objects that are **not** ready-made components are corrected. A fastener-holder post within **1 cm of a housing wall** is made **flush against that wall** (a post joined to the wall acts as a stiffening rib), and every part placed **ON** a surface is proven with `check_overlap` **against that very surface's owner**, an intersection diagnosed with a snapshot of the contact and fixed by fitting the **response part** (recess, relief, pocket, counterbore, chamfer) while the geometry of a ready-made component is never corrected. The housing is designed around its wiring and electronics: the actuator sits with the free space its connector/plug and cable bend need, every sensor cable enters through a modelled technical hole (grommet seat), and the main housing reserves a flat area with bosses/standoffs and screw holes for the control boards ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Fasteners and mounting** — every bolt has its **HOLE in both joined parts** (clearance + head recess in one, threaded/pilot/insert hole in the other, one per fastener on the same measured pitch), and a connection is proven on **BOTH** joined objects: the holes are enumerated on each part, matched **one-to-one** and checked for **COAXIALITY** in the assembled position (one snapshot along the shared axis must show the near hole centred inside the far one), while a pair with holes on one side only, a different count or pitch, or axes that miss each other is not a mounting. A fastener is never accepted without its hole, and a mount, bracket, flange, pedestal top, board standoff or lid seat carries holes for a standard **M2…M8** fastener. An object attached by fastening holes, screws, bolts or clamps is **always its own separate body** and is never united, cut or booleaned into the body it is fastened to, and a fastener (screw, nut, washer, standoff, insert, dowel, clamp screw) is its own top-level object inside the **`fasteners`** group — never a part of a `Cross::Link`, never fused into a link's body. A ready-made component is mounted **only through its EXTERNAL fastenings** — the **EMPTY** plain or threaded holes on its housing, feet, ears or external brackets that take your screw — while a hole already filled by one of the product's own screws (head visible) is an **INTERNAL** fastening that holds the product together and is never a robot seat; an ambiguous pattern is settled by measurement plus a targeted snapshot along the hole axis, and a component with no external fastening is held by a designed clamp, collar or bracket. A ready-made component is **never fused** into a housing or another body, and an actuator has a **SEAT** and is bolted down by the housing's **RESPONSE holes** — one response hole per actuator fastening hole, coaxial with it in the assembled position — because a seat alone never fastens an actuator ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Wheels** — the tires must never intersect each other, the frame or a neighbouring link: with **all** wheels installed the wheel set is proven by a `get_snapshot` of the chassis from `top` (plus one `isometric`) and the wheels on **one side** are checked **pair by pair** with `check_overlap`, an intersection fixed in the **geometry** (wheelbase, wheel width, radius or the hull side) with `modify_object`, never by nudging a link. The wheel axles belong in the **LOWER part of the chassis** so the greater part of the radius stays below the hull and works as ground clearance, measured with `measure_geometry` and read on the `top` and `side` snapshots. A **hub / in-wheel / direct-drive motor IS the wheel**: it already carries the rim, the tyre and the **tread pattern**, so no separate wheel is modelled on top of it (only a bare servo / gearmotor gets a modelled wheel around its measured shaft) ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Sensors** — sensors must never block each other's view (offset above/below/left/right, never back-to-back), and a circular sensor such as a lidar needs a free field of view in every direction. The parent joint of a sensor link is the point the sensor looks FROM, so its centre sits **strictly on the camera lens or the lidar scanning organ** (dome / rotating head), never on the housing, the bracket or the pedestal top, and the joint frame is **photographed** after installation and after every correction, its labelled `X`/`Y`/`Z` axes read against +X forward, +Y left and +Z up. A lidar must stand on a **real pedestal** — a modelled column, mast or boss with its own mounting flange, bolt holes into the parent and screw holes into the lidar base — whose height is derived with `measure_geometry` from the tallest obstacle around the joint, and the pedestal is built **BEFORE** the sensor link that sits on its top. A sensor link always gets its sensor, and a sensor box that houses a camera carries, on the wall opposite the lens, either a real **opening** or a **transparent lid/window** with no opaque object covering the lens or crossing the field of view ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Positioning and joints** — the position of a link is the cumulative product of the `Origin` of every parent joint above it and its own `MountedPlacement`, so the tree is a **dependency chain**: a joint is set into its required position and orientation **FIRST** and the link body is oriented only **afterwards**, working from the root downwards (a link oriented before its joint is silently moved again, and a joint corrected after its subtree exists drags the whole subtree with it). The joint of a link sits **strictly in the CONTACT ZONE** where that link meets its parent link — on the shared mounting interface (mating faces, bearing or bushing seat, shaft/bore, flange, clevis ears), never in the air between two separated links and never buried inside one body. The same order holds for a manual placement, and `set_placement_between` / `set_placement_between_sensor_link_and_parent` are preferred because they place the joint and the link together in one call. Every part of the robot has its **own link** and is positioned only through that link (the source objects are hidden in the finished document), the only exceptions being **fasteners and wires**, which are positioned as their source objects in absolute coordinates. A link keeps its body placement independently of the joint `Origin`, so after `set_placement_between` the link can sit on its seat and the joint be turned correctly while the body is still turned the wrong way round — the **LINK** is then rotated with `rotate_object` about the needed axis, the joint is not re-oriented and the placement is not repeated ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Electronics** — the board set is complete only when **every function of the robot** has hardware behind it: a **voltage conversion/regulation** stage per supply rail, **control** (host/SBC and a driver per actuator bus), **sensing** (the IMU and an interface board per sensor family), **communication** (radio/Wi-Fi/RC/telemetry receiver) and the **power distribution** board with battery connector, main switch, fuses and current/voltage monitor, each a real purchasable part. A **real purchasable battery** is mounted inside a housing on its own seat, strap or bracket and wired to that board, its capacity derived from the **power budget** (every actuator, board and sensor current plus regulator losses at the real duty cycle, divided into the pack's usable `Wh` after the depth-of-discharge margin) and giving at least **3 h** of autonomy for a wheeled robot and at least **30 min** for a multicopter. Every connected pair has a decided **interface** — signal type and protocol, connector family and pin count on both ends, voltage and current, wire gauge and route — and a real cable or adapter. Every cable, adapter lead and connector body is its own object in one top-level `App::DocumentObjectGroup` named exactly **`WiringHarnesses`** (never a `Cross::Link`, never a joint, never in the kinematic tree), named from the real position of its device (`WH-<FUNCTION>-<POSITION>`, e.g. `WH-DRV-RL`), plugged into the measured connectors and routed with straight runs and 90°/45° turns. Wires are **COLOUR-CODED by function** (red battery/main power, black ground, yellow +12 V, orange +5 V, blue logic/data, green sensor signal, white PWM/servo control, purple analog measurement, brown motor power, gray signal ground), the colour is part of the object's `Label` and of its BOM row, and one colour never carries two functions. Every PCB link gets `MaterialNotCalculate = True` before `calculate_mass_and_inertia` (a board carries hundreds of nested bodies), the exclusion is stated and the boards **named** in the final report, and the report's electronics summary gives one short line per component with its **purpose in the built system** ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **Final report and tables** — the robot's tables are no longer chat-only: **`BOM_Master`** has **10 columns A–J** (`#`, `Category`, `Name`, `Model / Variant`, `SKU / Part Number`, `Manufacturer`, `Qty`, `Notes`, `Price / unit`, `Price / lot`), one row per **unique** component grouped by exactly **seven categories** (`ELEC_MOD`, `SENSOR`, `ACTUATOR`, `POWER`, `FASTENER`, `CABLE`, `MECH`) separated by merged `══ <CATEGORY> ══` rows, numbered **continuously** and closed by a `TOTAL QTY` row and a `Price / lot` total, with prices **approximate** (a `NOTE` row states currency and date, and no `~` stands next to a price) and every column set to **twice the default width**. **`Power_Budget`** carries the same rows with the summary labels `Total Power Consumption`, `Total Battery Capacity` and `Estimated Runtime`, the runtime written as whole **HOURS plus the REMAINDER in MINUTES** (`H h MM min`, e.g. `3 h 25 min`). The agent instructions pin the **verified FreeCAD API** (`doc.addObject('Spreadsheet::Sheet', ...)`, `set()` takes **two strings**, formulas start with `=`, `setStyle`/`setBackground`/`mergeCells` accept **range** strings, `setColumnWidth` sizes the columns, `exportFile` writes **tab-separated** text) and the tables are created and filled in ONE `create_object` call as Phase-B step **13a**, after `calculate_mass_and_inertia` and a clean `doc_recompute()`. The chat message is a **summary of `BOM_Master`, never a second table** — at most **50 data rows** carrying only `#`, `Category`, `Name`, `Model / Variant` and `Qty`, with `Notes`, `Manufacturer` and `SKU / Part Number` dropped and one line stating that the full table is the `BOM_Master` Spreadsheet ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).

## Improvements

- **`get_objects_info` geometry block now reports object-level vertex and face names**: a vertex is given as `Vertex60` (the index used by the object itself, not by an internal shape) and a face name carries a `verified` flag with `name_unverified` when the token came from a fallback, so a path handed back to `set_placement_between` or `measure_geometry` resolves as expected. The default `max_internal_geometry_items` was lowered from `1000` to `100` to keep the answer small ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- **`check_overlap` is now bounded**: an AABB pre-pass prunes solids that cannot touch, distance queries are clipped to the remaining ranges and boolean intersections run under a face budget (`_OVERLAP_DISTANCE_FACE_BUDGET = 1000`, `_OVERLAP_BOOLEAN_FACE_BUDGET = 20000`). The result reports `min_distance_exact`, `aabb_gap` and a `skipped` list, so a heavy pair degrades into an explicit note instead of hanging the call ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- **`set_material` accepts a list of objects** (`object_names`) instead of a single object, applies the same card/density to all of them and returns a per-object error list, so a whole link group is materialised in one call ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py)).
- **`create_lcs` is disabled** in the tool registry — local coordinate systems are no longer the default way to attach a part; `set_placement_between` is the documented path ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`.roo/mcp.json`](.roo/mcp.json)).
- **The settings dialog sponsor block was rebranded** into a creator block, with the "RobotCAD creator block" heading and the "Building AI Agents for Business & Dev" line replacing the generic sponsorship ad ([`resources/ui/wb_settings.ui`](resources/ui/wb_settings.ui)).

## Fixes

- Fixed the **sensor field of view starting outside its parent joint**: the field of view of a sensor has to leave from the **parent joint** of the link that carries it, but `get_sensor_placement()` mixed the two frames — it took the **position** of the link (and was corrected with the link `MountedPlacement`) while taking only the **rotation** of the joint. A camera therefore began its frustum at the link base and, when `MountedPlacement` carried the seating offset, its near face was shifted by that offset; a lidar suffered worse, because its parent joint sat above the link base and the sector began at the link origin (a joint of an ancestor) instead of at the joint the lidar hangs from. The function now returns the parent joint frame — origin **and** orientation — for a sensor hosted by a link (or the joint frame for a joint sensor), so neither the link placement nor `MountedPlacement` moves or turns the view; the parent joint is resolved through the robot structure and, for a document that is not yet restored, through the joint that names the link as its child ([`freecad/cross/sensors/sensor_proxy.py`](freecad/cross/sensors/sensor_proxy.py)).
- Fixed the **export error of documents created with an older `ros2_controllers` configuration**: when the `ros2_controllers` repository version was raised and a controller gained new configuration parameters, an old controller object had no matching properties, so the export failed. `add_missing_controller_properties()`, `find_controller_data()` and `restore_controller_parameters()` now find the controller type in the current config, add only the missing properties (preserving the user's values) and restore parameters before the export; the parameter meta list is also filtered to names that actually exist as properties ([`freecad/cross/controller_proxy.py`](freecad/cross/controller_proxy.py), [`freecad/cross/robot_proxy.py`](freecad/cross/robot_proxy.py)).
- Fixed the **`AttributeError` during sensor and controller export** when a parameter listed in the object's meta list was not present as a property: the export now checks for the attribute, skips the parameter and warns that the sensor should be recreated, instead of aborting the whole export ([`freecad/cross/robot_proxy.py`](freecad/cross/robot_proxy.py)).
- Fixed the **Addon Manager breakage caused by import order**: `get_python_exe` was imported from `addonmanager_utilities`, which caches the Addon Manager interface before the GUI is available and leaves it broken for the whole session. The import now tries `freecad.utils` first and only then falls back to `addonmanager_utilities` ([`freecad/cross/__init__.py`](freecad/cross/__init__.py), [`freecad/cross/freecad_utils.py`](freecad/cross/freecad_utils.py)).
- Fixed **exceptions with an empty message reaching the agent bare**: FreeCAD's C++ layer often raises `RuntimeError()` with no text, so a failed MCP call returned an empty error. A `_describe_exception()` helper now prepends the exception class name (with the traceback's last frame when available) to the message ([`freecad/cross/mcp/main_thread.py`](freecad/cross/mcp/main_thread.py)).
- Fixed the **mass and inertia calculation for an object with a density but no material card**: `material_from_object()` falls back to the `MaterialDensity` property when no readable card exists, so a density set through `set_material(density=...)` is honoured by `calculate_mass_and_inertia` and by the mass/inertia command ([`freecad/cross/freecad_utils.py`](freecad/cross/freecad_utils.py), [`freecad/cross/ui/command_calculate_mass_and_inertia.py`](freecad/cross/ui/command_calculate_mass_and_inertia.py)).
- Fixed **`get_snapshot` showing an unfinished part, a blank one or a wrong highlight**: the capture makes the `Tip` of every body the target draws through visible (and restores it afterwards), it no longer returns a blank image when the target is hidden by a visibility gate, and the highlight overlay follows the actual placed geometry (including a body behind a link and a body whose `Tip` differs from the drawn shape) instead of the first available shape. Several successive fixes closed the remaining cases, including a subelement target and a target reached through nested links ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).

---

### Commits

- `602e717` — add '.distToShape(' to forbidden fragments in get_objects_info_via_api due to high load. Add instruction to set semantic name for random named components from library. Update mcp instructions.
- `bb9e090` — added forbidden code fragments to get_objects_info_via_api due to high load. Update agent instructions
- `4be4d97` — add WiringHarness to set_robot_visible. Update MCP intructions about boxes for PCB
- `f2e77bb` — make mcp tool - set_robot_visible param - hide_other_objects hide obly the top-level objects outside the robot, not their trees
- `1ca02c3` — update mcp tools insctructions
- `b701081` — update mcp tools descriptions and system prompt
- `d7bc27b` — make analytic tool be computational cheap
- `c040fc8` — fix sensor frustum
- `ce368e8` — update mcp tools
- `0b07caf` — add create_object, modify_object mcp tools
- `1f7533c` — add path hints for mcp Set Placement tools. Add tool call report instruction
- `23a846e` — update mcp instructions
- `e5145f2` — update sponsor block
- `9638cdd` — fix old controllers objects export error when ros2_controllers repo version was upped and controllers get new config parameters
- `ec41f16` — Merge PR #185: import get_python_exe from freecad.utils first
- `b8ba8e8` — fix get_snapshot mcp tool
- `a743928` — fix get_snapshot
- `f7f2932` — fix get_snapshot to subelement
- `196b876` — update mcp get_snapshot
- `2be7155` — improve get_objects_info geomenty block
- `df96afe` — update mcp tools
- `06e8528` — concentrate context
- `4fc2d0a` — improve get_snapshot mcp tool
- `b1e476b` — update mcp tools
- `fc4ffd0` — Import get_python_exe from freecad.utils first
- `5255b34` — let mcp set_material set only density
- `83d9808` — improve check_overlap
- `b8dc24f` — update mcp tools instructions
- `934e360` — update mcp tools instructions
- `ce579c6` — move mcp tools description to one place. Replace descriptions with 20 worlds summary. Tokens economy tactic.
- `7dbe3e0` — update mcp tools
- `8d82b18` — fix left in construction tree internal structure elements of deleted bodies.
- `f7cde95` — update mcp tools
- `c7f4c20` — update mcp tools

---

# RobotCAD — Release v12.10.6

**Date:** 2026-10-29

## New features

- Added the **`view` parameter to the `get_snapshot` MCP tool**: the camera can now be turned to `isometric` (default), `axonometric`, `top`, `bottom`, `front`, `rear`, `left` or `right` (aliases `iso`, `axo`, `back`, `side`, `default`), so a part can be inspected from several directions with one call per side. The orientation is applied **before** the fit, so every view keeps the same framing and only the viewpoint changes; an unknown name raises a `ValueError` listing the accepted values instead of silently producing an isometric image, and the text block of the result now names the view used ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py)).

## Improvements

- **Objects are now addressed by `Label` instead of `Name`** in the MCP tools: the arguments were renamed accordingly — `create_links_filled(object_labels)`, `create_joints_filled(link_labels_in_order)`, `get_objects_info(object_labels)` and `calculate_mass_and_inertia(robot_or_link_labels)`; a `Name` is still accepted as a fallback. The agent instructions now require passing the human-readable `Label` and reporting objects by it ([`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py), [`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`create_joint` `name` semantics documented**: `name` applies ONLY to a joint created without links (both `parent_link` and `child_link` empty); when both links are given the joint is created between them and named automatically, so the passed `name` is ignored ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- **Compressed the MCP agent instructions and tool descriptions** (about 1000 lines removed from [`docs/mcp_agent.md`](docs/mcp_agent.md), [`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py) and [`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)) to cut the context an agent has to read, without dropping the workflow rules.
- **Joint axes must be identified by their `X` / `Y` / `Z` labels only**: the axis-colour hints were removed from the instructions and descriptions, since the labels are drawn on the snapshot itself ([`docs/mcp_agent.md`](docs/mcp_agent.md)).
- **`measure_geometry` reports the exact geometry type** of the measured subelement (`curve_type` for an edge, `surface_type` for a face), so a non-circular result (`circular == false`) is self-explanatory ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Added a **demo link for agentic assembling with the MCP server** to the README ([`README.md`](README.md)).

## Fixes

- Fixed **`measure_geometry` failing to find the radius of a circular edge/face** given as a FULL subelement path (e.g. `wheel001.Cylinder.Face2`): the subelement kind was read from the beginning of the path instead of its last segment, so `Face`/`Edge` was never recognised. The kind is now taken from the last segment, with the shape's own `ShapeType` as a fallback when the path carries no token ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Fixed the **circular geometry type detection**: a trimmed circle (`Part.ArcOfCircle`) or a torus (`Toroid` vs. `Part::GeomToroid`) was not recognised by the exact class-name comparison, so a rim or a hole reported `circular == false`. The type is now normalised (and verified with `isDerivedFrom`) in a single helper ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Fixed the **wrong radius/center/axis of a circle on a placed or rotated link**: the radius was read from the **globally placed** shape, where a general transform (`transformShape`) may convert a `Cylinder`/`Circle` into a B-spline and hide its radius. The parameters are now read from the shape in the object's own coordinate system and only the returned `center`/`axis` are moved to global coordinates ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Fixed the **radius of a planar disc** (the flat end of a cylinder): it was measured only when the outer wire consisted of exactly one circular edge, so a disc whose boundary was split into arcs (or that had a coaxial hole) reported no radius. Every circular edge of the outer wire is now considered and the largest one wins ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).

---

### Commits

- `3785b0a` — bump version
- `d3c8d99` — add various view options to get_snapshot tool
- `96dab3a` — compression of instructions and tool descriptions
- `aef1df1` — fix measure_geometry for circles. Set prefer labels usage instead of names. Remove colors info about axis, force to use only axis labels. Add info about autonaming filled joints.
- `4de930a` — Update README with demo link for MCP server

---

# RobotCAD — Release v12.10.5

**Date:** 2026-10-28

## New features

- Added **sensor support to the MCP tools**: `list_sensor_types`, `create_sensor` and `set_placement_between_sensor_link_and_parent`, so an agent can add a sensor to a link, joint or robot and position a forward-looking sensor (camera, vertical lidar) correctly ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Added **controllers / `ros2_control` support to the MCP tools**: `list_controller_types`, `create_controller`, `get_robot_controllers`, `list_controller_parameters`, `set_controller_parameter` and `set_controller_parameters` ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Added the **`measure_geometry` MCP tool** — exact measurements in millimetres: the distance between two faces/edges/vertices (real minimum gap, center distance, per-axis delta) or the radius/diameter/axis of a circular edge or cylindrical/spherical/toroidal face. References use the same full subelement path as `set_placement_between`; a bare object name is rejected with a hint naming the correct prefix ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).

## Improvements

- **`create_collision` → `create_collisions`**: collisions are now created for several links/robots in one call, with either one type for every element or a list parallel to `link_or_robot`. A robot covers all its links; its links passed explicitly are skipped, so nothing is collision-ised twice ([`freecad/cross/mcp/tool_schemas.py`](freecad/cross/mcp/tool_schemas.py)).
- **`get_object_info` → `get_objects_info`**: detailed information about several objects is now returned in one call, with unresolvable names collected under `errors` instead of aborting the request ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- **`get_snapshot`**: added the `object_name` parameter — it selects an object/joint and fits the view onto it, so a joint's axes fill the frame; `get_snapshot` is registered with `structured_output=False` so the image block reaches the agent as an image instead of being re-serialized into truncated text ([`freecad/cross/mcp/server.py`](freecad/cross/mcp/server.py)).
- **Joint snapshots are annotated with `Z` / `X` / `Y` axis letters**, drawn just past the tip of the matching arrow and in the same color, so the labels follow the selection highlight. The letter height is proportional to the joint's `AxisLength` and each label is offset beside its arrow in the image plane (new `text_3d()` helper in [`freecad/cross/coin_utils.py`](freecad/cross/coin_utils.py)).
- The **stdio MCP proxy forwards the remote content blocks unchanged** (instead of flattening them to text), so an image result stays an image ([`freecad/cross/mcp/stdio_server.py`](freecad/cross/mcp/stdio_server.py)).
- Rewritten **MCP agent instructions** ([`docs/mcp_agent.md`](docs/mcp_agent.md)): the sides of a part are defined **as seen from behind** the object, a controller-selection and parameter workflow was added, and geometric values must be obtained with `measure_geometry` instead of estimated from bounding boxes.
- The **"Set placement - sensor"** workflow was extracted into [`set_placement_sensor()`](freecad/cross/wb_utils.py), so the GUI command and the MCP tool share one implementation ([`freecad/cross/ui/command_set_placement_fast_sensor.py`](freecad/cross/ui/command_set_placement_fast_sensor.py)).
- Documented the **JSON shape of `list_controller_parameters` results** in the MCP agent instructions: `current_value` is always JSON — a link/joint parameter reports the object **name** (pass it straight back to `set_controller_parameter`), a vector reports `[x, y, z]`, a placement reports `{x, y, z, q0, q1, q2, q3}` and a quantity reports its plain number ([`docs/mcp_agent.md`](docs/mcp_agent.md)).

## Fixes

- Fixed **MCP tool calls blocking on modal dialogs**: many workbench helpers report problems with a modal `QMessageBox`, which froze the GUI thread (and therefore the tool call waiting for it) until a human clicked "OK". GUI message boxes are now suppressed while a tool runs, `ask_confirmation`/`show_notification` do not block, and the emitted messages are recorded and returned to the agent ([`freecad/cross/mcp/main_thread.py`](freecad/cross/mcp/main_thread.py), [`freecad/cross/freecad_utils.py`](freecad/cross/freecad_utils.py), [`freecad/cross/freecadgui_utils.py`](freecad/cross/freecadgui_utils.py)).
- Fixed the **full traceback printed to the FreeCAD console** when an MCP tool got a wrong object (e.g. `set_placement_between_sensor_link_and_parent`). Anticipated `RuntimeError`/`ValueError` failures are converted to the SDK's `ToolError`, which is logged at INFO without a traceback and hands the real reason to the agent (new [`freecad/cross/mcp/errors.py`](freecad/cross/mcp/errors.py)).
- Fixed the **`PydanticSerializationError: Unable to serialize unknown type: <class 'FeaturePython'>` crash of `list_controller_parameters`**: link/joint parameters (`joints`, `*_wheel_names`, frames, ...) hold `DocumentObject` instances and the raw `getattr()` value was passed straight to the MCP SDK's pydantic serializer. Values are now reduced to JSON — a document object to its `Name`, a vector to `[x, y, z]`, a placement to `{x, y, z, q0..q3}`, a quantity to its plain number — so the reported name can be passed straight back to `set_controller_parameter` ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Fixed the **same serialization crash for every other MCP tool**: tool results are now passed through one JSON-safe converter in [`get_tools()`](freecad/cross/mcp/tools_registry.py), so a FreeCAD value leaking out of any tool can no longer crash the SDK after the tool has already succeeded (`get_snapshot` is exempt because it returns MCP content blocks) ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Fixed the **white / blank snapshot of a joint**: a `Cross::Joint` has no `Shape`, so `Std_ViewFitSelection` had an empty bounding box and left the camera where it was. The camera is now fitted to the joint's coin root node and the Qt event loop is pumped before the capture, so the arrows and labels are rendered ([`freecad/cross/mcp/tools_registry.py`](freecad/cross/mcp/tools_registry.py)).
- Fixed the **console warning spam `AttachEngine3D::calculateAttachedPlacement: InertialCS ...`**: [`suppress_console_warnings()`](freecad/cross/freecad_utils.py) silenced only the `Console` observer, while FreeCAD also writes to `ReportOutput` (the GUI "Report view"), `StatusBar` and `NotificationAreaObserver`. The `Wrn` stream of every console observer is now disabled for the block and restored afterwards ([`freecad/cross/freecad_utils.py`](freecad/cross/freecad_utils.py), [`freecad/cross/wb_utils.py`](freecad/cross/wb_utils.py)).
- Fixed the **ROS 2 `none` parameter type** (filter chains such as `sensor_filter_chain` / `filter_chain`), which raised a spurious "Unknown parameter type" warning: it is now mapped to `App::PropertyString`. The misspelled map name `ROS2_CONTROLLERS_PARAMS_TO_FRECAD_PROP_MAP` was renamed to `ROS2_CONTROLLERS_PARAMS_TO_FREECAD_PROP_MAP` ([`freecad/cross/wb_constants.py`](freecad/cross/wb_constants.py), [`freecad/cross/controller_proxy.py`](freecad/cross/controller_proxy.py), [`freecad/cross/sensors/sensor_proxy.py`](freecad/cross/sensors/sensor_proxy.py)).

---

### Commits

- `859255f` — fix `list_controller_parameters` raising an unexpected exception (make tool results JSON-safe, document `current_value` shape)
- `0ae8d64` — bump version
- `1b42e9b` — add measure_geometry mcp tool
- `3159d1e` — add axis labels when snapshop of joint. Fix white screen when snapshot
- `f1f687d` — fix error stacktrace to console when set_placement_between_sensor_link_and_parent get wrong object
- `449f486` — fix console warn spam - "AttachEngine3D::calculateAttachedPlacement:InertialCS"
- `6ad5990` — add sensors and controllers manipulation to mcp tool. Fix get_snapshot mcp tool.

---

# RobotCAD — Release v12.10.4

**Date:** 2026-10-23

## Fixes

- Fixed **joints of a re-imported model losing their parent/child links** when a copy of the same model (e.g. **fingeredu**) already exists in the document. FreeCAD uniquifies the duplicate labels (adding a `001` suffix), while [`set_joint_enum()`](freecad/cross/robot_proxy.py) builds the `Parent` / `Child` enumerations from the link labels but restored the previous value from its `Label2` (URDF) name, which is no longer part of the new enumeration. The value was therefore silently reset to `''` and the joints ended up with no parent/child. The previous value is now resolved to the label that is actually part of the new enumeration before restoring it ([`freecad/cross/robot_proxy.py`](freecad/cross/robot_proxy.py)).
- Fixed the **wrong joint placement and link `MountedPlacement` of the duplicate copy** when the same model (e.g. **fingeredu**) is imported twice into one document (e.g. `finger_upper_to_middle_joint` off its correct position). [`_add_ros_joint()`](freecad/cross/robot_from_urdf.py) stored the raw **URDF** link names into `Parent` / `Child`, while [`_canonicalize_joint_axis()`](freecad/cross/robot_from_urdf.py) and [`_set_child_placement()`](freecad/cross/robot_from_urdf.py) resolve those links through [`ros_name()`](freecad/cross/wb_utils.py) (the label). Because FreeCAD uniquifies the duplicate labels (adding a `001` suffix), the resolution failed and the axis-canonicalization and child-placement compensation silently did nothing, leaving the joints and links of the copy with wrong `Origin` / `MountedPlacement`. The URDF names are now resolved to the labels of the robot's own links before assigning `Parent` / `Child` ([`freecad/cross/robot_from_urdf.py`](freecad/cross/robot_from_urdf.py)).

---

### Commits

- `445cb30` — bump version
- `e833b66` — fix error when import duplicated urdf to same document (same error occurs in models library when import model duplicate to same document)

---

# RobotCAD — Release v12.10.3

**Date:** 2026-10-06

## Fixes

- Fixed the **level-of-detail (Real / Visual / Collision) links of a link falling to the root of the construction tree** after importing a model (e.g. **fingeredu**) or toggling `ShowReal` / `ShowVisual` / `ShowCollision`. FreeCAD does not always rebuild the branch of an `App::Part` after its generated children are deleted and recreated, so the new links were shown at the root even though they were still children of the part. [`refresh_objects_trees()`](freecad/cross/freecadgui_utils.py) re-queries the affected branches (expanding then restoring their state) so FreeCAD shows the links under their actual parent without touching the rest of the tree ([`freecad/cross/link_proxy.py`](freecad/cross/link_proxy.py)).

---

### Commits

- `674c8a2` — bump version
- `7bc1278` — fix lod (Real, Visual, Collision) links subelements dropping to root of building tree

---

# RobotCAD — Release v12.10.2

**Date:** 2026-10-05

## Improvements

- **Dynamic World Generator** (Gazebo map editor, [`modules/Dynamic_World_Generator`](modules/Dynamic_World_Generator)): obstacle and wall colors are now chosen from a **color palette** (`QColorDialog`) instead of typing a color name. The selected color is stored as an exact RGB tuple (`0.0..1.0`), so the canvas preview and the saved SDF always match, and arbitrary palette colors survive a save/load round-trip ([`code/utils/color_button.py`](modules/Dynamic_World_Generator/code/utils/color_button.py), [`code/utils/color_utils.py`](modules/Dynamic_World_Generator/code/utils/color_utils.py), [`code/classes/world_manager.py`](modules/Dynamic_World_Generator/code/classes/world_manager.py)).

## Fixes

- **Dynamic World Generator** — fixed the **silent loss of wall/obstacle changes when Gazebo is installed but not running**: `apply_changes()` skipped writing the SDF whenever the Gazebo service call returned a non-zero code (the supported "generate SDF without a running Gazebo" workflow). Model changes are now always persisted to the SDF file, while runtime service calls are best-effort and gated on a running simulation ([`code/classes/world_manager.py`](modules/Dynamic_World_Generator/code/classes/world_manager.py)).
- **Dynamic World Generator** — fixed **duplicate/overwriting model names**: names were derived from `len(models) + 1`, which collides after removing a model or loading a world (silently overwriting an existing model). Unique names are now generated ([`code/classes/pages/walls_design_page.py`](modules/Dynamic_World_Generator/code/classes/pages/walls_design_page.py), [`code/classes/pages/static_obstacles_page.py`](modules/Dynamic_World_Generator/code/classes/pages/static_obstacles_page.py)).
- **Dynamic World Generator** — fixed an **uncaught `ValueError` when adding a wall** with a non-numeric width/height, and an `AttributeError` in the worlds list refresh before a world/simulation was selected ([`code/classes/pages/walls_design_page.py`](modules/Dynamic_World_Generator/code/classes/pages/walls_design_page.py)).
- Fixed a possible **garbage-collection of the World Generator FreeCAD command**, which could invalidate its QAction and make the menu/toolbar entry unusable; the command instance is now kept in a module-level reference ([`freecad/cross/ui/command_world_generator.py`](freecad/cross/ui/command_world_generator.py)).

---

### Commits

- `b7500f1` — Dynamic_World_Generator: add color picker (palette `QColorDialog` instead of text input; store exact RGB)
- `9f2e208` — Dynamic_World_Generator: fix bugs (always persist model changes to SDF; unique model names; guard wall numeric input; fix worlds list refresh before simulation selection)
- `f62004f` — update Dynamic_World_Generator (fix bugs, add color picker); keep a module-level reference to the `WorldGenerator` FreeCAD command instance
- `f41ea10` — bump version

---

# RobotCAD — Release v12.10.1

**Date:** 2026-10-04

## Fixes

- Fixed a **regression in the MJCF → URDF converter** that tilted some previously-correct joints (e.g. the `FR_calf_joint` / `FL_calf_joint` / `RL_calf_joint` / `RR_calf_joint` of **go1**, and the **spot** knees). Joint limits are now widened to include the home pose **only for joints on a closed kinematic loop** (detected from MuJoCo `connect` / `weld` equality constraints); ordinary joints keep their exact MJCF range and are clamped at home as before ([`freecad/cross/mjcf_urdf_mujoco.py`](freecad/cross/mjcf_urdf_mujoco.py)). This restores the correct tilt of the non-loop joints while keeping the loop joints (e.g. **Cassie** `foot-crank` / `foot`) correct. The converter cache version is bumped to `13`.
- Fixed **URDF import of models whose `<transmission>` blocks have no `<hardwareInterface>`** (e.g. Cassie `cassie_v4.urdf`). `urdf_parser_py` rejects such transmissions with a `ParseError`, which made the Models Library import fail; all `<transmission>` elements are now stripped before parsing ([`freecad/cross/urdf_loader.py`](freecad/cross/urdf_loader.py)).
- Fixed the wording of the Models Library import options: "Don't create solids (quick view only)" and "Remove splitters (edges) from solid`s faces (usefull for Set Placement but increases import time)" ([`freecad/cross/ui/dynamic_ui/models_library.py`](freecad/cross/ui/dynamic_ui/models_library.py)).

---

### Commits

- `6398f0a` — bump version
- `f8814f4` — fix option description
- `f1ca6e4` — fix transmission tag removing when import urdf
- `ced6f8f` — fix mjcf to urdf convertion

---

# RobotCAD — Release v12.10.0

**Date:** 2026-10-03

## New features

- Added a **dependency installation system**: the Python packages required by the workbench are now checked and installed in a unified way (into `~/.local/share/FreeCAD/AdditionalPythonPackages`), with a new dependencies dialog ([`freecad/cross/dependencies.py`](freecad/cross/dependencies.py), [`freecad/cross/ui/dependencies_dialog.py`](freecad/cross/ui/dependencies_dialog.py)).
- Added **MJCF import from the Models Library**: models in MJCF format can be imported directly, using the new MJCF → URDF converter ([`freecad/cross/mjcf_utils.py`](freecad/cross/mjcf_utils.py)).
- Added **xacro import** support for the Models Library.
- Added a **search filter** to the Models Library.
- Updated the **Robots Library** to `robot_descriptions` v3.
- Added a **cloning progress bar** to the Models Library.

## Improvements

- **Performance optimization for URDF import**: `RobotProxy` now has a batch mode that disables loop recalculation of joint Parent/Child and other `onChange` events during import ([`freecad/cross/robot_from_urdf.py`](freecad/cross/robot_from_urdf.py)).
- Added **time metrics** to the URDF importer.
- Models loaded from the library now receive a **semantic name**; the active document is checked/created when the Models Library is used, and adding a model to an empty document is handled correctly.
- `create_without_solids` (remove solid splitter) is now **enabled by default** in the Models Library import; option description fixed.
- Improved **MCP tools**: better `set_placement_between` and rotation usage, geometric spatial perception via `get_object_info`, positioning algorithm added to the agent instructions, `get_snapshot` reactivated, and the `axis` parameter removed from `create_joint`.
- Removed the **PyQt5 dependency** — replaced with FreeCAD's integrated PySide.
- Updated the `ros2_controllers` and `Dynamic_World_Generator` modules.

## Fixes

- Fixed the **MJCF to URDF converter** (joint type orientation and collision generation).
- Fixed the new controllers parameter type (`''` / `none`).

---

### Commits

- `8e03a8c` — set semantic name for models gotten from MJCF and xacro from Models Library; check and create active doc when using Models Library; check adding model from Models Lib to empty doc
- `6e8616a` — add dependencies installation system
- `9c50362` — remove PyQt5 dependency because replaced with FreeCAD's integrated PySide
- `efbff83` — update ros2_controllers module
- `c4dbacb` — add search filter to Models Library
- `1748124` — fix MJCF to URDF converter
- `d761e8b` — fix MJCF to URDF conversion
- `d1c232b` — set create_without_solids as default in Models Library; fix option description
- `cf20dec` — fix Models Library MJCF some joint type orientation
- `c38dfca` — fix Models Library MJCF collision generation
- `ed3458d` — fix Models Library MJCF to URDF collision generation
- `a2e6b33` — fix MJCF import from Models Library
- `d3e81e4` — reactivate get_snapshot MCP tool
- `dc6e1da` — add cloning progressbar to Models Library
- `89130a3` — add MJCF import from Models Library
- `eff159c` — improve MCP tools
- `5768897` — improve MCP tools
- `0d817d4` — improve MCP set_placement_between
- `4e15c81` — improve MCP set_placement_between
- `3b74913` — remove axis param from create_joint
- `9b23be9` — add positioning algorithm to instruction of MCP
- `7c5b323` — fix MCP tools
- `061aa32` — decrease set_placement_between MCP tool description
- `d568bcc` — improve MCP tools
- `2cacb76` — improve MCP Set Placement and Rotation tools usage; add geometric spatial perception to agent by get_object_info
- `2907003` — add xacro import opportunity for Models Library
- `3b03197` — fix new controllers param type - `''`
- `0b2f480` — activate by default remove_solid_splitter option from Models Library import
- `738ff7c` — add time metrics to robot_from_urdf
- `269733d` — fix message
- `a66ea6a` — use batch mode of RobotProxy for URDF import
- `83dac77` — add batch mode to onChange and set_joint_enum in RobotProxy
- `28a6b0e` — update to robot_descriptions v3 (Robots Library)
- `fd9fb87` — update Dynamic_World_Generator; swap PyQt5 to FreeCAD's PySide
- `9fdb2d2` — remove installation of PyQt5
- `a37ff33` — bump version

---

# RobotCAD — Release v12.9.2

**Date:** 2026-09-25

## Fixes

- Fixed the **probability of `Real`, `Visual`, and `Collision` links appearing at the root of the construction tree**: when the group of a `Cross::Link` is reset in `update_fc_links()`, objects that are no longer part of the new group are now removed from the document. Removal is safe if the object was already deleted (e.g. old FreeCAD links removed earlier in the same method), no error is raised in that case.

---

### Commits

- `7eeed89` — fix probability of Real, Visual, and Collision links appearing at the root of the construction tree.
- `4e5ba06` — bump version

---

# RobotCAD — Release v12.9.1

**Date:** 2026-09-24

## Fixes

- Fixed the **orientation of the field-of-view visualization of sensors** (camera frustum and lidar sector): the visualization is now oriented along the **parent joint** of the link the sensor is attached to (X forward, Z up, Y left), not along the link itself, which can be rotated arbitrarily relative to the joint (e.g. by `MountedPlacement`). The parent joint frame is recovered from the link's own properties (`link.Placement * link.MountedPlacement.inverse()`), so the correct orientation is also shown right after loading a document, without depending on the robot structure being fully restored.

---

### Commits

- `22a2217` — fix placement of sensor visualization of field of view
- `aaf2b2b` — fix Set placement - sensor tool description
- `752d166` — fix sensor visualization field of view after file loaded
- `dad705b` — bump version

---

# RobotCAD — Release v12.9.0

**Date:** 2026-09-19

## New features

- Added a **built-in MCP server (Model Context Protocol)** that lets an external LLM agent (for example, Roo, Cline or Continue in VS Code, or Claude Desktop) control the RobotCAD document: create robots, links, joints and collisions, position and rotate objects, set materials, compute mass and inertia, select objects and take 3D view snapshots.
  - **Streamable HTTP transport**: the server runs inside the FreeCAD process in a background thread at `http://127.0.0.1:8006/mcp`, started/stopped from the new **MCP Agent** toolbar button dialog (**Start server**).
  - **stdio transport**: a bridge process [`freecad/cross/mcp/stdio_server.py`](freecad/cross/mcp/stdio_server.py) that connects to the FreeCAD HTTP server and re-exposes the same tools over stdio (for agents that do not support the HTTP transport).
  - **Copy config buttons** in the MCP Agent dialog: **Copy HTTP config** and **Copy stdio config** paste ready-to-use snippets into the agent's MCP settings.
  - 20+ registered tools covering the full robot-building workflow (creation, positioning via `set_placement_between` contact-zone snapping, rotation, LCS, collisions, materials, mass/inertia, joint values, inspection, snapshots). See the tool reference in [`docs/mcp_agent.md`](docs/mcp_agent.md).
  - A workflow guide for the agent (general algorithm, positioning, joints, collisions, materials, inspection, best practices) is exposed via the `instructions_to_work_with_tools` tool.

## Improvements

- **Refactored dependency installation** ([`freecad/cross/packages.py`](freecad/cross/packages.py)): Python packages required by the workbench (including the `mcp` package for the MCP server) are installed into ~/.local/share/FreeCAD/AdditionalPythonPackages in a unified way.

---

### Commits

- `e7421b8` — Add MCP server. Refactor dependies installation.
- `56d031b` — bump version

---

# RobotCAD — Release v12.8.0

**Date:** 2026-09-09

## New features

- Added a **field-of-view (frustum) visualization for camera-type sensors** based on the sensor parameters (`horizontal_fov`, image `width`/`height`, `clip.near`/`clip.far`). The frustum is drawn as a green truncated pyramid in the direction the camera looks at (Gazebo convention: X forward), and is updated when the camera parameters or the sensor placement change.
- Added a **field-of-view visualization for `gpu_lidar` sensors** based on the lidar parameters: a red sector with **80% transparency** spanning the `scan.horizontal` and `scan.vertical` angle ranges between the `range.min` and `range.max` distances (angles/range read by their full parameter path, e.g. `lidar___scan___horizontal___min_angle`).
- The field-of-view visualization of sensors (camera frustum and lidar sector) is now **toggleable with the Space key in both directions** (show and hide), like the robot object: the visualization is drawn into a registered FreeCAD display-mode node, whose visibility is managed by FreeCAD itself (previously the Space key could only show but not hide it).

## Improvements

- **Space-key visibility toggling now works for robot links and joints** (show and hide, both directions): the joint markers (axes and actuation indicators) are drawn into a registered display-mode node, and a display-mode node was added to the link as well, so FreeCAD manages their visibility natively. The visibility of the children (parts, sensors) follows the visibility of their link/joint.

---

### Commits

- `9e8d26c` — add camera type sensors frustum (field of view). Add toggleable visibility (by space button) of frustum (field of view) of camera
- `dece195` — add field of view for gpu_lidar sensor
- `0bf44d2` — make toggleable visibility of robot link and joint by space button
- `822a042` — bump version

---

# RobotCAD — Release v12.7.1

**Date:** 2026-09-05

## Fixes

- Fixed **duplicate `App::Part` wrappers** when binding the same body again via the **New filled robot links** tool (`make_robot_links_filled()`): if a body is already wrapped, its existing `App::Part` wrapper is now **reused** instead of creating a new one. The find-or-create logic is shared between `make_robot_link_filled()` and the manual binding of link elements (`Real`/`Visual`/`Collision`), so the "find existing wrapper" mechanism is not duplicated.

## Improvements

- A robot link created with the **New Link** tool now shows its **Real** geometry by default (`ShowReal = True`), so the view does not have to be toggled before using the **Set Placement** tools for this type of link creation.

---

### Commits

- `9542311` — fix robot link element (visual, real) wrapper recreation when bind same body via make_robot_links_filled()
- `28d99af` — make "ShowReal = True" of new robot link made via "New Link" tool. Let oportunity to not change vision before use Set Placement tools for that type of robot link creation.
- `4c67d5b` — bump version

---

# RobotCAD — Release v12.7.0

**Date:** 2026-09-04

## Improvements

- **Robot link elements bound manually via the FreeCAD Data tab** (`Real`, `Visual`, `Collision` of a Cross::Link) are now **wrapped the same way as in the "filled links" tools**: each manually added object is automatically wrapped into an `App::Part` containing an `App::Link` to the object, the wrapper is hidden and stored into the `robot_parts` container, and the original object is hidden and moved to `robot_parts_origins`.
  - Applies to raw geometry objects **and** to `App::Link` objects that do not point to an `App::Part` (such links are wrapped themselves, preserving their placement and the reference to the linked object).
  - Objects already managed by RobotCAD (`App::Part` wrappers and `App::Link` to a part, `Cross::*` objects) are kept as-is, so programmatic flows (filled-links creation, URDF/KK import, assembly conversion) are **not** double-wrapped.
  - Wrapping is skipped while restoring documents created by older versions, so existing data is preserved when opening a file.

---

### Commits

- `18480da` — add wrapper (Part) for manually added robot link element (real, visual, collision). Manually means via Elements of Data tab of robot link
- `282e6da` — bump version

---

# RobotCAD — Release v12.6.9

**Date:** 2026-08-28

## Fixes

- Fixed the **Assembly → Robot** converter for joints that reference `Part::LocalCoordinateSystem` (LCS) objects: this second type of coordinate system is now detected by `is_lcs()` and handled correctly as a joint reference.

---

### Commits

- `81586f8` — add second type of coordinate system (Part::LocalCoordinateSystem) to CS detection (is_lcs); fix Assembly to RobotCAD conversion with that type of CS as references of joints

---

# RobotCAD — Release v12.6.8

**Date:** 2026-08-26

## Fixes

- A **modal error** is now shown when activating a joint **mimic** without setting the `MimickedJoint` property (previously the error was silenced).

---

### Commits

- `d3ec61b` — set modal error when activated mimic of joint and don't set MimickedJoint (previously silenced error)

---

# RobotCAD — Release v12.6.7

**Date:** 2026-08-17

## Fixes

- Fixed an error in **collision creation** for objects obtained via a link from an **external document**: the temporary collision source object is now removed from its own document (instead of the active one).
- Added **document recomputing** after collision creation, so the created collision objects are properly updated in the model tree.

---

### Commits

- `4a2c970` — fix error in collision creation for objects gotten by link from external document. Add doc recomputing after collision creation

---

# RobotCAD — Release v12.6.6

**Date:** 2026-08-17

## Improvements

- Added the **RobotCAD Display Version** tool — shows the RobotCAD workbench version in a dialog.
- The **Reload Workbench** developer tool is now hidden from the workbench menu.

---

### Commits

- `6672011` — add RobotCAD Display Version tool. Hide Reload Workbench developer tool

---

# RobotCAD — Release v12.6.5

**Date:** 2026-08-16

## Fixes

- Fixed the URDF export for meshes retrieved from an **external document via a link**: the document name is now used as a prefix for the mesh filename, fixing a bug when meshes with the same name came from different external documents.

---

### Commits

- `ce2dd25` — add document prefix for meshes retrieved from an external document via a link

---

# RobotCAD — Release v12.6.4

**Date:** 2026-08-15

## Improvements

- **Set Placement** tools now support `Part::LocalCoordinateSystem` (LCS) objects, not only `PartDesign::CoordinateSystem`.
- **Set Placement** tools now work correctly with links to parts/bodies from **external documents**.
- LCS references from external documents are now handled correctly by **Set Placement** tools.
- The **Set Placement as group** tool now allows selecting **2 LCS in the same robot link** (including grouped selection).
- Added a clear error message when trying to convert a FreeCAD Assembly without any joint.

## Fixes

- Fixed the **Assembly → Robot** converter: previously, an assembly with only one joint did not create a robot joint — conversion now works correctly.
- Fixed `get_child_joints()` in `wb_utils.py` — child joint lookup now uses the correct link name (rare error case).
- Fixed the **Set Placement with hold downstream chain** tool.

---

### Commits

- `55647e3` — let work Set Placement tools with links to external document part/bodies
- `8461986` — let lcs tool references from external docs works with Set Placement tools
- `c5c8f1a` — support `Part::LocalCoordinateSystem` for Set Placement tools
- `a457d0c` — fix Set Placement with hold downstream chain tool
- `bbaeab8` — fix `get_child_joints()` in `wb_utils.py`
- `a8da16a` — let Set Placement as group use 2 LCS in same robot link
- `fcaf439` — fix Assembly to Robot converter in case with only 1 joint
- `63ef0ae` — add error message when trying to Convert Assembly without any joint

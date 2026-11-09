"""Pure-Python tool schemas for the RobotCAD MCP server.

This module must NOT import FreeCAD or any workbench module, so that the
standalone stdio bridge can load it without triggering the heavy workbench
package initialization (``freecad/cross/__init__.py``).

Each entry maps a tool name to a JSON-schema-like dict with ``properties`` and
``required``. The schemas mirror the signatures in ``tools_registry.py``.
Descriptions are kept terse to minimize agent token usage.
"""

from __future__ import annotations

TOOL_SCHEMAS: dict[str, dict] = {
    'list_documents': {
        'properties': {},
        'required': [],
    },
    'create_document': {
        'properties': {
            'name': {
                'type': 'string',
                'description': (
                    'Document name (default "Unnamed"); a document with that name '
                    'is activated instead of being created twice'
                ),
            },
        },
        'required': [],
    },
    'set_active_document': {
        'properties': {
            'name': {
                'type': 'string',
                'description': 'Document Name (preferred) or Label to make active',
            },
        },
        'required': ['name'],
    },
    'close_document': {
        'properties': {
            'name': {
                'type': 'string',
                'description': 'Document Name (preferred) or Label to close',
            },
            'discard_changes': {
                'type': 'boolean',
                'description': (
                    'Confirm closing WITHOUT saving (contents are discarded). '
                    'Required for a non-empty or modified document; the call '
                    'refuses without it.'
                ),
            },
        },
        'required': ['name'],
    },
    'move_objects_to_document': {
        'properties': {
            'object_labels': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Labels (preferred) or Names of the objects to move; children '
                    'of a container travel with it. Name the container (App::Part) '
                    'or the PartDesign::Body, never a single feature. Broken parts '
                    'are repaired, not refused (renumbered sub-element references '
                    'restored, a still-failing feature suppressed); repairs are '
                    'reported in "repaired"/"repairs", and an object no repair '
                    'saves is removed and listed in "errors". The part arrives '
                    'with a VISIBLE body Tip and an intact construction tree '
                    '("tips_made_visible"). Always read "success", "health" and '
                    '"repairs".'
                ),
            },
            'document': {
                'type': 'string',
                'description': 'Target document (Name or Label), e.g. the project document',
            },
            'source_document': {
                'type': 'string',
                'description': (
                    'Document holding the objects (the active document by default), '
                    'e.g. a GenCAD temporary document'
                ),
            },
        },
        'required': ['object_labels', 'document'],
    },
    'create_robot': {
        'properties': {
            'name': {'type': 'string', 'description': 'Robot name (default "Robot")'},
        },
        'required': [],
    },
    'create_link': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Cross::Robot name or Label'},
            'name': {'type': 'string', 'description': 'Link name (default "Link")'},
            'add_to_robot': {'type': 'boolean', 'description': 'Add to robot (default true)'},
        },
        'required': ['robot'],
    },
    'create_links_filled': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Cross::Robot name or Label'},
            'object_labels': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Labels of the objects (Part/Body/App::Link) to fill links '
                    'from, in link order (Name accepted as fallback)'
                ),
            },
        },
        'required': ['robot', 'object_labels'],
    },
    'create_joint': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Cross::Robot name or Label'},
            'name': {
                'type': 'string',
                'description': (
                    'Joint name (default "Joint"); used ONLY for a joint without '
                    'links. With parent_link and child_link it is named '
                    'automatically.'
                ),
            },
            'parent_link': {'type': 'string', 'description': 'Parent link name'},
            'child_link': {'type': 'string', 'description': 'Child link name'},
            'type': {'type': 'string', 'description': 'fixed, revolute, prismatic, continuous, ...'},
            'lower': {'type': 'number', 'description': 'Lower limit (deg or mm)'},
            'upper': {'type': 'number', 'description': 'Upper limit (deg or mm)'},
            'effort': {'type': 'number', 'description': 'Max effort (N or Nm)'},
            'velocity': {'type': 'number', 'description': 'Max velocity (deg/s or mm/s)'},
        },
        'required': ['robot'],
    },
    'create_joints_filled': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Cross::Robot name or Label'},
            'link_labels_in_order': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Link Labels in connection order (Name accepted as fallback); '
                    'first is the spider hub'
                ),
            },
            'connect_type': {
                'type': 'string',
                'enum': ['chain', 'spider'],
                'description': 'chain = consecutive, spider = all to first',
            },
        },
        'required': ['robot', 'link_labels_in_order'],
    },
    'create_collisions': {
        'properties': {
            'link_or_robot': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Link/robot names or Labels. A robot covers all its links; '
                    'links passed explicitly are skipped (no duplicates).'
                ),
            },
            'type': {
                'oneOf': [
                    {
                        'type': 'string',
                        'enum': ['copy', 'box', 'sphere', 'cylinder_z', 'cylinder_x', 'cylinder_y'],
                    },
                    {
                        'type': 'array',
                        'items': {
                            'type': 'string',
                            'enum': ['copy', 'box', 'sphere', 'cylinder_z', 'cylinder_x', 'cylinder_y'],
                        },
                    },
                ],
                'description': (
                    'One type for all elements, or a list parallel to '
                    'link_or_robot. Default "copy" (exact geometry). Primitives '
                    '(from the bounding box) ONLY on explicit request.'
                ),
            },
        },
        'required': ['link_or_robot'],
    },
    # set_object_placement is disabled: set_placement_between is the default
    # positioning method. Re-add the schema only on explicit request.
    # 'set_object_placement': { ... },
    'set_placement_between': {
        'properties': {
            'target': {
                'type': 'string',
                'description': (
                    'Link or joint to position. NOT a camera-like sensor link '
                    '(use set_placement_between_sensor_link_and_parent). A link '
                    'with only a HORIZONTAL lidar is positioned here, then its '
                    'parent joint is rotated about Z.'
                ),
            },
            'ref1': {
                'type': 'string',
                'description': (
                    "Reference on the PARENT link: Real-element subelement "
                    "('real_l_chassis001_.chassis001.Box.Face3') or an LCS; a robot "
                    'link (l_...) cannot be a ref.'
                ),
            },
            'ref2': {
                'type': 'string',
                'description': (
                    'Reference on the CHILD link, same format; joined to ref1 by '
                    'their centers.'
                ),
            },
            'move': {
                'type': 'string',
                'enum': ['leaf', 'child_branch', 'parent_tree'],
                'description': "'leaf' (default) = final chain element only; others are advanced",
            },
        },
        'required': ['target', 'ref1', 'ref2'],
    },
    'rotate_object': {
        'properties': {
            'object_name': {'type': 'string', 'description': 'Joint, link or LCS name'},
            'axis': {
                'type': 'string',
                'enum': ['x', 'y', 'z'],
                'description': (
                    'Orienting a link: rotate its JOINT (local Z = functional '
                    'axis). Mirroring a link to the parent\'s other side: rotate '
                    'the LINK 180 about X (not Z).'
                ),
            },
            'angle_deg': {'type': 'number', 'description': 'Angle in degrees'},
        },
        'required': ['object_name'],
    },
    'create_lcs': {
        'properties': {
            'link': {'type': 'string', 'description': 'Cross::Link name or Label'},
            'subelement': {
                'type': 'string',
                'description': (
                    "Real-element subelement ('real_l_chassis001_.chassis001.Box."
                    "Face3'); short forms 'chassis001.Box.Face3' / 'Box.Face3' "
                    'accepted; empty = Real origin. Only on explicit request.'
                ),
            },
        },
        'required': ['link'],
    },
    'set_placement_vision_mode': {
        'properties': {
            'robot': {
                'type': 'string',
                'description': 'Cross::Robot name; empty = all robots',
            },
        },
        'required': [],
    },
    'set_material': {
        'properties': {
            'object_name': {'type': 'string', 'description': 'Link or robot name'},
            'material_card_path': {
                'type': 'string',
                'description': '.FCMat path or material name (e.g. "ABS-Generic")',
            },
            'density': {
                'type': 'number',
                'description': 'Density kg/m^3 (from the card if omitted)',
            },
            'card_name': {'type': 'string', 'description': 'Material card name'},
        },
        'required': ['object_name'],
    },
    'calculate_mass_and_inertia': {
        'properties': {
            'robot_or_link_labels': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Robot Label, or a list of link Labels (Name accepted as '
                    'fallback)'
                ),
            },
        },
        'required': ['robot_or_link_labels'],
    },
    'set_joint_values': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Robot name'},
            'values': {
                'type': 'object',
                'additionalProperties': {'type': 'number'},
                'description': 'Joint name -> value (deg or mm)',
            },
        },
        'required': ['robot', 'values'],
    },
    'list_scene_objects': {
        'properties': {},
        'required': [],
    },
    'get_objects_info': {
        'properties': {
            'object_labels': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Object Labels to describe in one call (Name accepted as '
                    'fallback when the Label is ambiguous)'
                ),
            },
            'max_internal_geometry_items': {
                'type': 'integer',
                'minimum': 100,
                'description': 'Max faces/vertices returned per object (default 1000, minimum 100)',
            },
        },
        'required': ['object_labels'],
    },
    'change_visibility': {
        'properties': {
            'object_labels': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Objects to show or hide in one call (Label preferred, Name '
                    'as fallback)'
                ),
            },
            'visible': {
                'type': 'boolean',
                'default': True,
                'description': 'Target visibility (default true = show)',
            },
            'include_tip': {
                'type': 'boolean',
                'default': True,
                'description': (
                    'Also make the Tip (last feature of the build chain) visible. A '
                    'hidden Tip keeps a body invisible in snapshots, so keep it on '
                    'for bodies; false touches only the object itself'
                ),
            },
        },
        'required': ['object_labels'],
    },
    'doc_recompute': {
        'properties': {
            'document': {
                'type': 'string',
                'default': '',
                'description': (
                    'Document Name/Label to recompute (default: the active '
                    'document)'
                ),
            },
        },
        'required': [],
    },
    'check_overlap': {
        'properties': {
            'parent': {'type': 'string', 'description': 'Parent object/link name or Label'},
            'child': {'type': 'string', 'description': 'Child object/link name or Label'},
            'tolerance': {
                'type': 'number',
                'description': 'Touch tolerance in mm (default 1e-6); a shared face is not an overlap',
            },
        },
        'required': ['parent', 'child'],
    },
    'measure_geometry': {
        'properties': {
            'ref1': {
                'type': 'string',
                'description': (
                    "REQUIRED full subelement path "
                    "('real_l_wheel001_.wheel001.Cylinder.Face2') or an LCS name; a "
                    'bare object name is rejected.'
                ),
            },
            'ref2': {
                'type': 'string',
                'description': (
                    'Second reference, same format. Omit to measure the RADIUS of a '
                    'circular edge or a cylindrical/spherical/toroidal/conical face.'
                ),
            },
            'mode': {
                'type': 'string',
                'enum': ['auto', 'distance', 'radius'],
                'description': (
                    "'auto' (default): distance when ref2 is given, radius "
                    "otherwise. 'distance' = min gap + center distance + per-axis "
                    "delta; 'radius' = radius/diameter/center/axis."
                ),
            },
        },
        'required': ['ref1'],
    },
    'get_snapshot': {
        'properties': {
            'width': {'type': 'integer', 'description': 'Width (default 1024)'},
            'height': {'type': 'integer', 'description': 'Height (default 768)'},
            'format': {'type': 'string', 'enum': ['png', 'jpg', 'bmp'], 'description': 'Image format'},
            'object_name': {
                'type': 'string',
                'description': (
                    'Focus object (part/link/joint) as Label, or Name when the Label '
                    'is empty/ambiguous; it is selected and the view fitted onto it. '
                    'Empty = fit the whole scene.'
                ),
            },
            'view': {
                'type': 'string',
                'enum': [
                    'isometric',
                    'axonometric',
                    'top',
                    'bottom',
                    'front',
                    'rear',
                    'left',
                    'right',
                ],
                'description': (
                    "Side the camera looks from (default 'isometric'); call once per "
                    'side. Verification is MANDATORY: at least isometric, top, '
                    'front and one side for every link and installation, and BOTH '
                    'sides for symmetric parts (wheels, arms, sensor pods) — they '
                    'must be mirror images with the correct face towards the '
                    "chassis. Aliases: 'iso', 'axo', 'back', 'side', 'default'."
                ),
            },
            'isolate': {
                'type': 'boolean',
                'default': True,
                'description': (
                    'Targeted capture (default true): with object_name given, hide '
                    'unrelated objects so only the focus part is visible, then '
                    'restore visibility; its children and parents stay visible. '
                    'False = keep the whole scene.'
                ),
            },
            'subelement': {
                'type': 'string',
                'default': '',
                'description': (
                    "Targeted sub-element capture: full path "
                    "'<real_link>.<inner_link>.<feature>.FaceN' (or EdgeN/VertexN) "
                    'frames THAT face/edge/vertex alone — use it for mounting '
                    'seats, attachments and joint axes. The owning object is fitted '
                    'first, then the camera moves to the sub-element and stays '
                    'outside the contour; other objects are hidden and restored. '
                    'MANDATORY for the seat of an installed ready-made part (wheel '
                    'on its servo, bracket on its boss, bearing in its housing): '
                    'capture the seat and confirm with measure_geometry that the '
                    'shaft/bore, pin/hole and bolt pattern are coaxial and '
                    'concentric — a shifted seat is fixed in the geometry, never by '
                    'moving the link.'
                ),
            },
            'gap_mm': {
                'type': 'number',
                'default': 30.0,
                'description': (
                    'Camera-to-object gap for a sub-element capture, in mm: 30 '
                    '(default) to 100; values outside are clamped. Only with '
                    'subelement.'
                ),
            },
        },
        'required': [],
    },
    'download_step_part': {
        'properties': {
            'query': {
                'type': 'string',
                'default': '',
                'description': (
                    'Fuzzy search text; tokens are ANDed. Start specific but not '
                    'overconstrained (e.g. "M3 SHCS 12"). The catalog has NO '
                    'DETAILED WHEELS: a "wheel" hit is a primitive disc — search '
                    "the wheel's servo/motor instead and model the wheel with GenCAD"
                ),
            },
            'part_id': {
                'type': 'string',
                'default': '',
                'description': 'Catalog record id to fetch instead of searching',
            },
            'download': {
                'type': 'boolean',
                'default': True,
                'description': (
                    'Download the STEP file (default true). False = search only '
                    'and return the matching items'
                ),
            },
            'all_results': {
                'type': 'boolean',
                'default': False,
                'description': 'With download, download every item of the returned page',
            },
            'out_dir': {
                'type': 'string',
                'default': '',
                'description': (
                    'Directory for the STEP files (default: system temp directory). '
                    'Files are never written outside it'
                ),
            },
            'filename': {
                'type': 'string',
                'default': '',
                'description': (
                    'Explicit filename for ONE downloaded part (only with '
                    'download=true, all_results=false)'
                ),
            },
            'overwrite': {
                'type': 'boolean',
                'default': False,
                'description': 'Overwrite an existing file instead of failing',
            },
            'limit': {
                'type': 'integer',
                'minimum': 1,
                'default': 10,
                'description': 'Search page size (the API caps it at 500)',
            },
            'page': {
                'type': 'integer',
                'minimum': 1,
                'default': 1,
                'description': '1-based search page',
            },
            'tags': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': 'Tag facets (values ORed)',
            },
            'categories': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': 'Category facets (values ORed)',
            },
            'families': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': 'Family facets (values ORed), e.g. "feetech"',
            },
            'standards': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': 'Standard facets (values ORed), e.g. "ISO 4762"',
            },
            'timeout': {
                'type': 'number',
                'default': 30.0,
                'description': 'HTTP timeout in seconds',
            },
        },
        'required': [],
    },
    'import_step_file': {
        'properties': {
            'path': {
                'type': 'string',
                'description': (
                    'Path of the downloaded .step file (from the step.parts '
                    'downloader). Absolute, or relative to the FreeCAD working '
                    'directory. The active document receives the part, so '
                    'activate the project document first.'
                ),
            },
            'name': {
                'type': 'string',
                'default': '',
                'description': (
                    "Optional Label for the imported part (default: the file "
                    "stem), e.g. 'servo_sts3215'. Applied when the file imports "
                    'as a single top-level object.'
                ),
            },
        },
        'required': ['path'],
    },
    'create_objects_by_code': {
        'properties': {
            'code': {
                'type': 'string',
                'description': (
                    'FreeCAD Python code AS RETURNED BY GenCAD (the insert-into-'
                    'active-document code of create_model/modify_model), passed '
                    'unchanged.'
                ),
            },
            'name': {
                'type': 'string',
                'default': '',
                'description': (
                    "Optional undo-transaction label (default 'GenCAD part'), "
                    'e.g. the link being built.'
                ),
            },
        },
        'required': ['code'],
    },
    'delete_objects': {
        'properties': {
            'names': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Labels (preferred) or Names of the objects to delete in the '
                    'active document, e.g. the previous objects of a link before '
                    're-running corrected GenCAD code. The content OWNED by them (a '
                    'body\'s features and Origin, a container\'s children) is '
                    'deleted too, so no orphan is left at the construction-tree '
                    'root; owned objects another object still uses are kept and '
                    'reported in "kept".'
                ),
            },
        },
        'required': ['names'],
    },
    'list_controller_types': {
        'properties': {},
        'required': [],
    },
    'create_controller': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Cross::Robot name or Label'},
            'type': {
                'type': 'string',
                'description': (
                    'ROS controller name (e.g. "diff_drive_controller") or plugin '
                    'class full name; see list_controller_types()'
                ),
            },
            'name': {'type': 'string', 'description': 'Optional Label for the created object'},
            'kind': {
                'type': 'string',
                'enum': ['controller', 'broadcaster'],
                'description': "Kind to create (default 'controller')",
            },
        },
        'required': ['robot', 'type'],
    },
    'get_robot_controllers': {
        'properties': {
            'robot': {'type': 'string', 'description': 'Cross::Robot name or Label'},
        },
        'required': ['robot'],
    },
    'list_controller_parameters': {
        'properties': {
            'controller': {'type': 'string', 'description': 'Controller/broadcaster name or Label'},
        },
        'required': ['controller'],
    },
    'set_controller_parameter': {
        'properties': {
            'controller': {'type': 'string', 'description': 'Controller/broadcaster name or Label'},
            'parameter': {
                'type': 'string',
                'description': 'Full parameter name (nested names joined with "___")',
            },
            'value': {
                'description': (
                    'New value: scalar for plain parameters, object name(s) for '
                    'link/joint parameters'
                ),
            },
        },
        'required': ['controller', 'parameter', 'value'],
    },
    'set_controller_parameters': {
        'properties': {
            'controller': {'type': 'string', 'description': 'Controller/broadcaster name or Label'},
            'values': {
                'type': 'object',
                'description': 'Parameter full name -> value',
            },
        },
        'required': ['controller', 'values'],
    },
    'list_sensor_types': {
        'properties': {},
        'required': [],
    },
    'create_sensor': {
        'properties': {
            'element': {
                'type': 'string',
                'description': (
                    'Parent Cross::Link, Cross::Joint or Cross::Robot name or Label. '
                    'Every sensor needs its OWN link (create_link plus a fixed '
                    'create_joint first): the field of view is aimed through that '
                    'link\'s parent joint, so two sensors on one link cannot be '
                    'oriented independently.'
                ),
            },
            'type': {
                'type': 'string',
                'description': (
                    'Sensor name (e.g. "camera", "gpu_lidar", "imu", '
                    '"force_torque"); see list_sensor_types()'
                ),
            },
            'name': {'type': 'string', 'description': 'Optional Label for the created object'},
        },
        'required': ['element', 'type'],
    },
    'set_placement_between_sensor_link_and_parent': {
        'properties': {
            'sensor': {
                'type': 'string',
                'description': (
                    'Forward-looking link sensor (camera or vertical lidar): the '
                    'sensor object OR its sensor link. A HORIZONTAL lidar does not '
                    'use this tool.'
                ),
            },
            'ref_parent': {
                'type': 'string',
                'description': 'Reference on the parent link (Real-element subelement) or an LCS name',
            },
            'ref_sensor': {
                'type': 'string',
                'description': 'Matching reference on the sensor link, same format',
            },
        },
        'required': ['sensor', 'ref_parent', 'ref_sensor'],
    },
    'instructions_to_work_with_tools': {
        'properties': {
            'topic': {
                'type': 'string',
                'enum': [
                    'all',
                    'general_algorithm',
                    'step_parts',
                    'create_robot',
                    'positioning',
                    'joints',
                    'collisions',
                    'materials',
                    'controllers',
                    'sensors',
                    'inspection',
                    'best_practices',
                ],
                'description': (
                    'Section to return (default "all"); "general_algorithm" is the '
                    'source of truth, "step_parts" covers ready-made parts from the '
                    'step.parts catalog.'
                ),
            },
        },
        'required': [],
    },
}


def get_tool_schemas() -> dict[str, dict]:
    """Return the tool schemas dict."""
    return TOOL_SCHEMAS

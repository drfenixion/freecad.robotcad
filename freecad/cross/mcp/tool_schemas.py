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
                    'Labels (preferred) or Names to move; children travel with a '
                    'container. Name the App::Part or the PartDesign::Body, never a '
                    'single feature. Broken parts are moved repaired (see "repairs").'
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
                    'One type for all, or a list parallel to link_or_robot; default '
                    '"copy". Primitives ONLY on explicit request.'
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
                    'Link or joint to position; NOT a camera-like sensor link (a '
                    'horizontal lidar IS positioned here, then its joint turns about Z).'
                ),
            },
            'ref1': {
                'type': 'string',
                'description': (
                    "Parent reference: full Real subelement path "
                    "('real_l_chassis001_.chassis001.Box.Face3') or an LCS; a robot "
                    'link (l_...) is not a reference. EVERY level of the path must '
                    'be written out — the Real element link, each intermediate '
                    'link/part/body and the shape object; no level may be omitted.'
                ),
            },
            'ref2': {
                'type': 'string',
                'description': (
                    'Reference on the CHILD link, same format (the complete path '
                    'with all intermediate objects); joined to ref1 by their '
                    'centers.'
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
                    'Orienting a link: rotate its JOINT (local Z = functional axis). '
                    'Mirroring: rotate the LINK 180 about X, not Z.'
                ),
            },
            'angle_deg': {'type': 'number', 'description': 'Angle in degrees'},
        },
        'required': ['object_name'],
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
        'description': (
            'Set the material (card) and/or only the density of links/robots in '
            'ONE call; a density without a card is used directly for mass and '
            'inertia. Links inherit the material of the robot.'
        ),
        'properties': {
            'object_names': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Link and/or robot Labels (Name accepted as fallback); the '
                    'material/density is applied to all of them'
                ),
            },
            'material_card_path': {
                'type': 'string',
                'description': (
                    '.FCMat path or material name (e.g. "ABS-Generic"); omit to '
                    'set only the density'
                ),
            },
            'density': {
                'type': 'number',
                'description': (
                    'Density kg/m^3; used directly (no material card needed) and '
                    'overrides the card density when both are given'
                ),
            },
            'card_name': {'type': 'string', 'description': 'Material card name'},
        },
        'required': ['object_names'],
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
                    'Also show/hide the Tip; a hidden Tip draws nothing, so keep it '
                    'on for bodies'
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
                    'bare object name is rejected. Write out EVERY intermediate '
                    'object between the Real element link and the shape — e.g. '
                    "'real_l_ST_3235M_20211119_A_ASM001_.ST_3235M_20211119_A_ASM002."
                    "Part__Feature012.Face14' — a shortened path resolves to a "
                    'different element or fails.'
                ),
            },
            'ref2': {
                'type': 'string',
                'description': (
                    'Second reference, same full-path format with all intermediate '
                    'objects; omit to measure a radius.'
                ),
            },
            'mode': {
                'type': 'string',
                'enum': ['auto', 'distance', 'radius'],
                'description': "'auto' (default) picks by ref2; 'distance' or 'radius' forces one",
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
                    'Focus object (Label, else Name), framed by the capture. The '
                    'frame fits the SELECTION when the capture isolated the '
                    'target, and the WHOLE SCENE when other objects stay visible '
                    '(highlight_object, isolate_object=false), so neighbouring '
                    'parts are never cut by the near clipping plane. Required '
                    'unless "subelement" is given: a capture without a target is '
                    'rejected.'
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
                    "Camera side (default 'isometric'); call once per side. Aliases: "
                    "'iso', 'axo', 'back', 'side', 'default'."
                ),
            },
            'isolate_object': {
                'type': 'boolean',
                'default': True,
                'description': (
                    'True (default) = hide every unrelated object for the capture '
                    'and restore it afterwards, leaving the focus parents/children '
                    'visible; false = keep the whole scene in the frame. Forced off '
                    'while highlight_object is true, because the highlight is only '
                    'worth anything when the target is seen through its neighbours'
                ),
            },
            'keep_visible_objects': {
                'type': 'array',
                'items': {'type': 'string'},
                'default': [],
                'description': (
                    'Objects (Label or Name) that stay visible; their '
                    'parents/children are kept too and they are shown for the '
                    'capture, then their previous visibility is restored'
                ),
            },
            'hide_objects': {
                'type': 'array',
                'items': {'type': 'string'},
                'default': [],
                'description': (
                    'Objects (Label or Name) hidden for the capture, then '
                    'restored; the focus and keep_visible_objects are never hidden'
                ),
            },
            'highlight_object': {
                'type': 'boolean',
                'default': False,
                'description': (
                    'Highlight the focus object instead of hiding the rest: '
                    'draws a translucent green copy of its whole solid on top '
                    '(edges and vertices included, visible through the other '
                    'objects) and keeps the scene visible; only the sensor '
                    'field-of-view zones are hidden, to keep them out of the '
                    'image. The object keeps its own colours'
                ),
            },
            'only_robot_link': {
                'type': 'boolean',
                'default': False,
                'description': (
                    'true = capture only the dynamic App::Link of a robot link '
                    '(the link that carries the placement), refusing bodies that '
                    'are not linked; false = capture any object'
                ),
            },
            'subelement': {
                'type': 'string',
                'default': '',
                'description': (
                    "Targeted close-up: full path '<real_link>.<inner>.<feature>..."
                    "<shape_object>.FaceN' (or EdgeN/VertexN). Write EVERY "
                    'intermediate object out '
                    "— e.g. 'real_l_ST_3235M_20211119_A_ASM001_.ST_3235M_20211119_A_"
                    "ASM002.Part__Feature012.Face14'; a path that skips a level "
                    'resolves to another element of the same part. The sub-element '
                    'is selected in the 3D view (3 px outline) and framed at about '
                    '40% of the image. Use it for seats, bores, bolt patterns and '
                    'joint axes.'
                ),
            },
            'gap_mm': {
                'type': 'number',
                'default': 30.0,
                'description': (
                    'Minimum camera gap for a subelement capture, in mm (30-100); '
                    'the 40% framing increases the distance when the feature is '
                    'larger than that'
                ),
            },
        },
        'required': [],
    },
    'download_step_part_to_doc': {
        'properties': {
            'query': {
                'type': 'string',
                'default': '',
                'description': (
                    'Fuzzy search text; tokens are ANDed, e.g. "M3 SHCS 12". The '
                    'catalog has NO detailed wheels.'
                ),
            },
            'part_id': {
                'type': 'string',
                'default': '',
                'description': (
                    'Catalog record id to fetch instead of searching, e.g. '
                    '"stepper_motor_nema17_l0040_single_shaft"'
                ),
            },
            'name': {
                'type': 'string',
                'default': '',
                'description': (
                    'Name of the import transaction; default: the file stem'
                ),
            },
            'download': {
                'type': 'boolean',
                'default': True,
                'description': (
                    'Download AND import into the active document (default true). '
                    'False = search only, return the matching items'
                ),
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
    'delete_objects': {
        'properties': {
            'names': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': (
                    'Labels (preferred) or Names to delete. Owned content goes too; '
                    'objects a survivor still uses are kept ("kept").'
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
                    'Parent Cross::Link or Cross::Joint. Every link sensor needs its '
                    'OWN link already joined to the parent.'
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
                    'Forward-looking sensor (camera or vertical lidar): the sensor '
                    'object OR its sensor link; a horizontal lidar does not use this.'
                ),
            },
            'ref_parent': {
                'type': 'string',
                'description': (
                    'Reference on the parent link: full Real-element subelement path '
                    'with EVERY intermediate object, or an LCS name'
                ),
            },
            'ref_sensor': {
                'type': 'string',
                'description': (
                    'Matching reference on the sensor link, same full-path format '
                    'with all intermediate objects'
                ),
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
                    'approach_to_work',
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
                    'how_to_use_tools',
                    'best_practices',
                ],
                'description': (
                    'Section to return (default "all" = every section once, in '
                    'reading order).'
                ),
            },
        },
        'required': [],
    },
}


def get_tool_schemas() -> dict[str, dict]:
    """Return the tool schemas dict."""
    return TOOL_SCHEMAS

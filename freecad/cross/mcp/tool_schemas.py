"""Pure-Python tool schemas for the RobotCAD MCP server.

This module must NOT import FreeCAD or any workbench module, so that the
standalone stdio bridge can load it without triggering the heavy workbench
package initialization (``freecad/cross/__init__.py``).

Each entry maps a tool name to a JSON-schema-like dict with ``properties`` and
``required``. The schemas mirror the signatures in ``tools_registry.py``.

Every description is a summary: the type, the format and the ONE caveat that
changes how a value is chosen. Preconditions, pitfalls and result fields are
documented once, in the ``how_to_use_tools`` topic of
``instructions_to_work_with_tools``, so they are not repeated here.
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
                'description': 'Document name (default "Unnamed")',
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
                    'Confirm closing WITHOUT saving; required for a non-empty or '
                    'modified document'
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
                    'container'
                ),
            },
            'document': {
                'type': 'string',
                'description': 'Target document (Name or Label)',
            },
            'source_document': {
                'type': 'string',
                'description': (
                    'Document holding the objects (default: the active document)'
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
                    'Labels of the objects to fill links from, in link order; a '
                    'composite Part (library import) gives exactly ONE link'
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
                    'links'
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
                    'Link Labels in connection order; first is the spider hub'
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
                    'Link/robot names or Labels; a robot covers all its links'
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
                    '"copy"'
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
                    'Link or joint to position; NOT a camera-like sensor link'
                ),
            },
            'ref1': {
                'type': 'string',
                'description': (
                    "Parent reference: full Real subelement path "
                    "('real_l_chassis001_.chassis001.Box.Face3') or an LCS name"
                ),
            },
            'ref2': {
                'type': 'string',
                'description': 'Reference on the CHILD link, same full-path format',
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
                    'Orient a link through its JOINT; mirror it with the LINK 180 '
                    'about X'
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
            'Set the material card and/or only the density of links/robots in one '
            'call.'
        ),
        'properties': {
            'object_names': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': 'Link and/or robot Labels (Name accepted as fallback)',
            },
            'material_card_path': {
                'type': 'string',
                'description': (
                    '.FCMat path or material name (e.g. "ABS-Generic")'
                ),
            },
            'density': {
                'type': 'number',
                'description': 'Density kg/m^3; overrides the card density',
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
                'description': 'Robot Label, or a list of link Labels',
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
                    'fallback)'
                ),
            },
            'max_internal_geometry_items': {
                'type': 'integer',
                'minimum': 100,
                'description': (
                    'Max faces per object; each face lists its own vertices '
                    '(default 100, minimum 100)'
                ),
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
                    'Objects to show or hide in one call (Label preferred)'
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
                'description': 'Also toggle the Tip; a hidden Tip draws nothing',
            },
        },
        'required': ['object_labels'],
    },
    'doc_recompute': {
        'properties': {
            'document': {
                'type': 'string',
                'default': '',
                'description': 'Document Name/Label (default: the active document)',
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
                'description': 'Touch tolerance in mm (default 1e-6)',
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
                    "('real_l_wheel001_.wheel001.Cylinder.Face2') or an LCS name"
                ),
            },
            'ref2': {
                'type': 'string',
                'description': (
                    'Second reference, same full-path format; omit to measure a '
                    'radius'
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
                    'Focus object (Label, else Name); required unless "subelement" '
                    'is given. A robot link is captured through its "real_..." '
                    'element, which owns the shape and the placement. The part is '
                    'always photographed FINISHED and VISIBLE: the Tip of every '
                    'body the target draws through is made visible for the capture, '
                    'and so is every container that gates the target (a hidden '
                    'App::Part/App::Link draws none of its children), so a link '
                    'never shows a half-built chain and a part is never blank; an '
                    'intermediate feature is never drawn and the pre-capture '
                    'visibility is restored afterwards'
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
                    "Camera side (default 'isometric'); aliases 'iso', 'axo', "
                    "'back', 'side', 'default'"
                ),
            },
            'isolate_object': {
                'type': 'boolean',
                'default': True,
                'description': (
                    'Hide every unrelated object for the capture and restore it '
                    '(default true); false keeps the whole scene AND shows every '
                    'Cross::Link with the Tip it draws through, because a link '
                    'draws via its hidden "real_..." element links (so without '
                    'this the neighbours of the target were missing from the '
                    'frame). Independent of "highlight_object": both together give '
                    'the highlighted target alone in the frame. Only the target, '
                    'the Tip it draws through, and every container that GATES it '
                    'stay visible: an object inside a hidden App::Part/App::Link '
                    'draws nothing, so those containers (also the ones reached '
                    'through the link chain, e.g. a hidden source part) are shown '
                    'for the capture and restored afterwards. A link\'s expanded '
                    'source and its origin planes/axes are never shown'
                ),
            },
            'keep_visible_objects': {
                'type': 'array',
                'items': {'type': 'string'},
                'default': [],
                'description': 'Objects (Label or Name) that stay visible',
            },
            'hide_objects': {
                'type': 'array',
                'items': {'type': 'string'},
                'default': [],
                'description': (
                    'Objects (Label or Name) hidden for the capture and shown '
                    'again afterwards. One part can be DRAWN TWICE (its source '
                    'object draws itself, and an App::Link redraws it through '
                    'LinkedObject), so the name hides EVERY copy: the object, the '
                    'Tip it draws through, everything reached via Group, and the '
                    'LinkedObject source of every link in that tree (read by name '
                    '- a link made relative stores it as App::PropertyXLink, '
                    'which the generic link lookup does not enumerate). Hiding a '
                    'Cross::Link therefore works like hiding a body. The target '
                    'and "keep_visible_objects" are never hidden'
                ),
            },
            'highlight_object': {
                'type': 'boolean',
                'default': False,
                'description': (
                    'Show the target ITSELF as a hovered, green, '
                    'half-transparent object (its own drawing is restored '
                    'afterwards); combine with "isolate_object" as needed: '
                    'false sees it through its neighbours, true shows it alone. '
                    'It also gates the green overlay of a "subelement" close-up: '
                    'false photographs the feature in its own colour, true marks '
                    'it green'
                ),
            },
            'only_robot_link': {
                'type': 'boolean',
                'default': False,
                'description': (
                    'Strict addressing: true reads the target on the dynamic '
                    'App::Link ("real_...") of a robot link where the link really '
                    'sits, so the path MUST start with the robot link ("l_...") or '
                    'with its Real element ("real_l_...") and must stay ON the link '
                    '(never hop into the original object a link points to, e.g. '
                    'RS002 -> RS02); every other object is refused with an error - an '
                    'ordinary part, a source body shared by several links, or an '
                    'object inside the link tree named without the link; false '
                    'captures ANY object in its own right'
                ),
            },
            'subelement': {
                'type': 'string',
                'default': '',
                'description': (
                    "Targeted close-up: full path "
                    "'<real_link>.<inner>.<feature>...<shape_object>.FaceN' "
                    '(EdgeN/VertexN too)'
                ),
            },
            'gap_mm': {
                'type': 'number',
                'default': 100.0,
                'description': (
                    'Camera stand-off for a SUBELEMENT capture only, in mm '
                    '(30-500): the minimum distance to the element AND the zoom '
                    'of the frame. 30 is the tight close-up that fills the '
                    'frame, the default 100 shows the feature with room around '
                    'it and 500 the widest allowed frame. It has NO effect on an '
                    'object capture (empty "subelement"): that framing comes '
                    'from the fit itself and the value is ignored'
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
                'description': 'Fuzzy search text; tokens are ANDed, e.g. "M3 SHCS 12"',
            },
            'part_id': {
                'type': 'string',
                'default': '',
                'description': 'Catalog record id to fetch instead of searching',
            },
            'name': {
                'type': 'string',
                'default': '',
                'description': 'Import transaction name (default: the file stem)',
            },
            'download': {
                'type': 'boolean',
                'default': True,
                'description': 'Download AND import (default true); false = search only',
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
    'create_object': {
        'properties': {
            'code': {
                'type': 'string',
                'description': (
                    'FreeCAD Python that CREATES objects; run unchanged in the '
                    'active document, in one transaction. Aborts when the code '
                    'adds no object'
                ),
            },
        },
        'required': ['code'],
    },
    'modify_object': {
        'properties': {
            'code': {
                'type': 'string',
                'description': (
                    'FreeCAD Python that MODIFIES existing objects; run unchanged '
                    'in the active document, in one transaction. Aborts when the '
                    'code adds an object'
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
                    'Labels (preferred) or Names to delete; owned content goes too'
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
                'description': 'ROS controller name or plugin class full name',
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
                'description': 'Full parameter name (nested levels joined with "___")',
            },
            'value': {
                'description': (
                    'New value: scalar, or object name(s) for link/joint parameters'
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
                'description': 'Parent Cross::Link or Cross::Joint',
            },
            'type': {
                'type': 'string',
                'description': 'Sensor name, e.g. "camera", "gpu_lidar", "imu"',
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
                    'Forward-looking sensor (camera or vertical lidar) or its '
                    'sensor link'
                ),
            },
            'ref_parent': {
                'type': 'string',
                'description': (
                    'Reference on the parent link: full Real subelement path or an '
                    'LCS name'
                ),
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
                    'reading order)'
                ),
            },
        },
        'required': [],
    },
}


def get_tool_schemas() -> dict[str, dict]:
    """Return the tool schemas dict."""
    return TOOL_SCHEMAS

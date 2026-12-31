"""Functions that could have belonged to FreeCAD."""

from __future__ import annotations

from abc import ABC
from contextlib import contextmanager
from copy import copy
from dataclasses import dataclass
from itertools import dropwhile
import random
import string
from typing import Any, Iterable, Iterator, Optional
from typing import Dict, List, Tuple
import sys
import numpy as np
import FreeCAD as fc
import Part

from .utils import true_then_false
from . import wb_constants
# ``tr`` lives in ``gui_utils`` so all RobotCAD modules share one translation
# helper; it is re-exported here for the modules importing it from this one.
from .gui_utils import tr

try:
    from PySide import QtCore, QtGui
except:
    from PySide6 import QtCore, QtGui


# Keep this import order: try `freecad.utils` first. This module is imported
# before the GUI is up (FreeCAD.GuiUp == 0). Importing `addonmanager_utilities`
# at that point caches `addonmanager_freecad_interface` without GUI support
# (`loadUi` and `FreeCADGui` set to None), and the Addon Manager then fails
# to open.
try:
    # For v0.22/v1.0+/v26+:
    from freecad.utils import get_python_exe
except (ModuleNotFoundError, ImportError, AttributeError):
    # For v0.21:
    from addonmanager_utilities import get_python_exe


# Typing hints.
DO = fc.DocumentObject
DOList = Iterable[DO]

DATUM_TYPES = {
    'PartDesign::CoordinateSystem': 'LCS',
    'Part::LocalCoordinateSystem': 'LCS',
    'Sketcher::SketchObject': 'Sketch',
    'PartDesign::Plane': 'Plane',
    'PartDesign::Line': 'Axis',
    'PartDesign::Point': 'Point'
}

DATUM_FEATURES = {
    'LCS': ['X', 'Y', 'Z', 'XY', 'XZ', 'YZ'],
    'Sketch': ['X', 'Y'],
    'Plane': [],
    'Axis': [],
    'Point': []
}

# All possible datum features for quick lookup
ALL_DATUM_FEATURES = ['X', 'Y', 'Z', 'XY', 'XZ', 'YZ']


def with_fc_gui() -> bool:
    return hasattr(fc, 'GuiUp') and fc.GuiUp


def get_param(
    group: 'ParamGrp',
    param: str,
    default=None,
    _type=None,
) -> Any:
    """Return a parameter with type checking and default."""
    type_map = {
        'Integer': int,
        'Float': float,
        'Boolean': bool,
        'Unsigned Long': int,
        'String': str,
        int: int,
        float: float,
        bool: bool,
        str: str,
    }

    if group.IsEmpty() and (default is None):
        raise RuntimeError('Parameter {} not found'.format(param))

    if group.IsEmpty():
        return default

    if (_type is not None) and (_type not in type_map):
        raise ValueError('Unkown type')

    # group.GetBool() and similars return a default value of the given type
    # when the parameter is not found, so that we need to go through all
    # parameters to check if the parameter exists.
    for typ_, name, val in group.GetContents():
        if name != param:
            continue
        if (_type is not None) and (type_map[_type] is not type_map[typ_]):
            raise RuntimeError(
                'Parameter found with wrong type: {}'.format(
                typ_,
                ),
            )
        return val
    if default is None:
        raise RuntimeError('Parameter {} not found'.format(param))
    return default


def set_param(
    group: 'ParamGrp',
    param: str,
    value: Any,
) -> None:
    """Return a parameter with type checking and default."""
    fun_map = {
            int: 'SetInt',
            float: 'SetFloat',
            bool: 'SetBool',
            str: 'SetString',
    }

    if type(value) not in fun_map:
        raise ValueError('Unkown type')

    if type(value) is not bool:
        value = value.strip()

    getattr(group, fun_map[type(value)])(param, value)


# Adapted from https://github.com/FreeCAD/FreeCAD/blob
#   /fe9ebfc4c5ea5cd26786627434b4158171a80a29/src/Base/Tools.cpp#L155
# Function getIdentifier in Tools.cpp.
# The difference is that an underscore is added if `text` starts with a number,
# whereas getIdentifier replaces the first character.
def get_valid_property_name(text: str) -> str:
    """Return a valid property from any string."""
    # Check for first character whether it's a digit.
    if not text:
        return '_'
    if text[0] in string.digits:
        text = '_' + text
    # Strip illegal chars.
    valids = string.ascii_letters + string.digits
    return ''.join(c if c in valids else '_' for c in text)


def label_or(
        obj: DO,
        alternative: str = 'no label',
) -> str:
    """Return the `Label` or the alternative."""
    if not hasattr(obj, 'Label'):
        return 'not_a_FreeCAD_object'
    return obj.Label if hasattr(obj, 'Label') else alternative


# When an automated caller (the MCP agent) drives the workbench, the modal
# ``QMessageBox`` dialogs opened by ``message``/``warn``/``error`` would block
# the GUI thread — and therefore the very call waiting for it — until a human
# clicks "OK". The MCP bridge sets this flag while a tool runs so the dialogs
# are suppressed and only the console output is produced (the MCP tool returns
# the error text to the agent instead).
_gui_messages_suppressed: bool = False
# Messages emitted while suppression is active, so the MCP tool can report them
# back to the agent. ``_record_messages`` is enabled by the MCP bridge.
_recorded_messages: list[dict] = []
_record_messages: bool = False


def set_gui_messages_suppressed(suppressed: bool, record: bool = False) -> None:
    """Enable/disable the suppression of the modal GUI message boxes.

    When ``suppressed`` is true, ``message``/``warn``/``error`` still write to
    the FreeCAD console but do not open a ``QMessageBox``. This is used by the
    MCP bridge so an automated agent is never blocked by a modal dialog.

    ``record`` additionally starts/stops recording of the emitted messages.
    """
    global _gui_messages_suppressed, _record_messages
    _gui_messages_suppressed = suppressed
    if record and suppressed:
        _record_messages = True
    elif not suppressed:
        _record_messages = False


def consume_recorded_messages() -> list[dict]:
    """Return and clear the messages emitted while suppression was active."""
    global _record_messages
    recorded = list(_recorded_messages)
    _recorded_messages.clear()
    _record_messages = False
    return recorded


def _record_message(level: str, text: str) -> None:
    if _record_messages:
        _recorded_messages.append({'level': level, 'text': text})


def _message_box(icon, text: str) -> None:
    """Open a modal message box, unless GUI output is suppressed."""
    if not fc.GuiUp or _gui_messages_suppressed:
        return
    diag = QtGui.QMessageBox(icon, wb_constants.WORKBENCH_NAME, text)
    diag.setWindowModality(QtCore.Qt.ApplicationModal)
    diag.exec_()


def message(text: str, gui: bool = False) -> None:
    """Inform the user."""
    fc.Console.PrintMessage(text + '\n')
    _record_message('info', text)
    if gui:
        _message_box(QtGui.QMessageBox.Information, text)


def warn(text: str, gui: bool = False) -> None:
    """Warn the user."""
    fc.Console.PrintWarning(text + '\n')
    _record_message('warning', text)
    if gui:
        _message_box(QtGui.QMessageBox.Warning, text)


# Observers that render console output. ``Console`` is the terminal/stdout
# logger, ``ReportOutput`` feeds the GUI "Report view" panel, ``StatusBar``
# and ``NotificationAreaObserver`` show short notifications. FreeCAD's
# ``AttachEngine3D`` writes its warnings through *all* of them, so silencing
# only ``Console`` (as an earlier version did) still left the message in the
# Report view, which is what the user sees as console spam.
_CONSOLE_OBSERVERS = (
    'Console',
    'ReportOutput',
    'StatusBar',
    'NotificationAreaObserver',
)


def _console_observers() -> tuple[str, ...]:
    """Return the names of the console observers to silence.

    The list is queried from FreeCAD so that observers added by other
    workbenches are covered too. Falls back to the known names when
    ``GetObservers`` is unavailable (e.g. ``freecadcmd``).
    """
    console = getattr(fc, 'Console', None)
    get_observers = getattr(console, 'GetObservers', None)
    if get_observers is None:
        return _CONSOLE_OBSERVERS
    try:
        available = tuple(get_observers())
    except Exception:
        return _CONSOLE_OBSERVERS
    # Keep the known order, then append any observer we did not list.
    known = tuple(o for o in _CONSOLE_OBSERVERS if o in available)
    extra = tuple(o for o in available if o not in _CONSOLE_OBSERVERS)
    return known + extra


@contextmanager
def suppress_console_warnings() -> Iterator[None]:
    """Silence the FreeCAD console warning streams for the enclosed block.

    Some FreeCAD C++ algorithms emit console warnings from a place the
    workbench can not intercept from Python (e.g. ``AttachEngine3D`` in the
    ``InertialCS`` map mode prints "inertia tensor has axis of symmetry. Second
    and third axes of inertia are undefined."). This context manager
    temporarily disables the ``Wrn`` stream of *every* console observer
    (``Console`` for the terminal, ``ReportOutput`` for the GUI "Report view",
    ``StatusBar``, ...) so such messages do not reach any of them, and restores
    the previous state on exit.
    """
    console = getattr(fc, 'Console', None)
    previous: dict[str, bool] = {}
    if console is not None:
        for observer in _console_observers():
            try:
                status = console.GetStatus(observer, 'Wrn')
            except Exception:
                # ``GetStatus`` is unavailable (e.g. ``freecadcmd``) or the
                # observer does not support the ``Wrn`` type.
                continue
            if status is None:
                continue
            try:
                console.SetStatus(observer, 'Wrn', False)
            except Exception:
                continue
            previous[observer] = bool(status)
    try:
        yield
    finally:
        for observer, status in previous.items():
            try:
                console.SetStatus(observer, 'Wrn', status)
            except Exception:
                pass


def error(text: str, gui: bool = False) -> None:
    """Log an error to the user."""
    fc.Console.PrintError(text + '\n')
    _record_message('error', text)
    if gui:
        _message_box(QtGui.QMessageBox.Critical, text)


def strip_subelement(sub_fullpath: str) -> str:
    """Return sub_fullpath without the last sub-element.

    A sub-element is a face, edge or vertex.
    Examples:

    - 'Face6' -> ''
    - 'Body.Box001.' -> 'Body.Box001'
    - 'Body.Box001.Face6' -> 'Body.Box001'

    Parameters
    ----------
    - subobject_fullpath: SelectionObject.SubElementNames[i], where
        SelectionObject is obtained with gui.Selection.getSelectionEx('', 0)
        (i.e. not gui.Selection.getSelectionEx()).
        Examples:
        - 'Face6' if you select the top face of a cube solid made in Part.
        - 'Body.Box001.' if you select the tip of a Part->Body->"additive
            primitive" in PartDesign.
        - 'Body.Box001.Face6' if you select the top face of a Part->Body->
            "additive primitive" in PartDesign.

    """
    if (not sub_fullpath) or ('.' not in sub_fullpath):
        return ''
    return sub_fullpath.rsplit('.', maxsplit=1)[0]


def get_subobject_by_name(
        object_: DO,
        subobject_name: str,
) -> Optional[DO]:
    """Return the appropriate object from object_.OutListRecursive."""
    for o in object_.OutListRecursive:
        if o.Name == subobject_name:
            return o


def get_subobjects_by_full_name(
        root_object: DO,
        subobject_fullpath: str,
) -> DOList:
    """Return the list of objects after root_object to the named object.

    The last part of ``subobject_fullpath`` is then a specific vertex, edge or
    face and is ignored.
    So, subobject_fullpath has the form 'name0.name1.Edge001', for example; in
    this case, the returned objects are
    [object_named_name0, object_named_name1].

    Parameters
    ----------
    - root_object: SelectionObject.Object, where SelectionObject is obtained
        with gui.Selection.getSelectionEx('', 0)
        (i.e. not gui.Selection.getSelectionEx()).
    - subobject_fullpath: SelectionObject.SubElementNames[i].
        Examples:
        - 'Face6' if you select the top face of a cube solid made in Part.
        - 'Body.Box001.' if you select the tip of a Part->Body->"additive
            primitive" in PartDesign.
        - 'Body.Box001.Face6' if you select the top face of a Part->Body->
            "additive primitive" in PartDesign.

    """
    objects = []
    names = strip_subelement(subobject_fullpath).split('.')
    subobject = root_object
    for name in names:
        subobject = get_subobject_by_name(subobject, name)
        if subobject is None:
            # This should not append.
            return []
        objects.append(subobject)
    return objects


def add_property(
        obj: DO,
        type_: str,
        name: str,
        category: str,
        help_: str,
        default: Any = None,
) -> tuple[DO, str]:
    """Add a dynamic property to the object.

    Return the `App::FeaturePython` object containing the property and the
    real property name.

    """
    name = get_valid_property_name(name)

    if name not in obj.PropertiesList:
        obj.addProperty(type_, name, category, tr(help_))
        if default is not None:
            setattr(obj, name, default)

    return obj, name


def get_properties_of_category(
        obj: DO,
        category: str,
) -> list[str]:
    """Return the list of properties belonging to the category."""
    properties: list[str] = []
    try:
        for p in obj.PropertiesList:
            if obj.getGroupOfProperty(p) == category:
                properties.append(p)
    except AttributeError:
        return []
    return properties


def is_derived_from(obj: DO, typeid: str, check_instance_doc_obj = True) -> bool:
    """Return True if the object is a object of the given type."""
    if check_instance_doc_obj and not isinstance(obj, DO):
        return False
    return hasattr(obj, 'isDerivedFrom') and obj.isDerivedFrom(typeid)


def has_type(obj: DO, typeid: str) -> bool:
    """Return True if the object has the given type, evaluating also its Proxy.

    Return True if
    - the object is derived from the given type
    - or obj.Proxy.Type is the given type
    - or obj._Type is the given type.

    """
    return (
        is_derived_from(obj, typeid)
        or (
            hasattr(obj, 'Proxy')
            and hasattr(obj.Proxy, 'Type')
            and obj.Proxy.Type == typeid
        )
        # Alternatively: some object have a `_Type` attribute.
        or (
            hasattr(obj, '_Type')
            and obj._Type == typeid
        )
    )


def is_body(obj: DO) -> bool:
    """Return True if the object is a 'Part::Box'."""
    return is_derived_from(obj, 'PartDesign::Body')


def is_box(obj: DO) -> bool:
    """Return True if the object is a 'Part::Box'."""
    return is_derived_from(obj, 'Part::Box')


def is_sphere(obj: DO) -> bool:
    """Return True if the object is a 'Part::Sphere'."""
    return is_derived_from(obj, 'Part::Sphere')


def is_cylinder(obj: DO) -> bool:
    """Return True if the object is a 'Part::Cylinder'."""
    return is_derived_from(obj, 'Part::Cylinder')


def is_mesh(obj: DO) -> bool:
    """Return True if the object is a 'Mesh::Feature'."""
    return is_derived_from(obj, 'Mesh::Feature')


def is_part_feature(obj: DO) -> bool:
    """Return True if the object is a 'Part::Feature'."""
    return is_derived_from(obj, 'Part::Feature')


def is_part(obj: DO) -> bool:
    """Return True if the object is a 'App::Part'."""
    return is_derived_from(obj, 'App::Part')


def is_origin(obj: DO) -> bool:
    """Return True if the object is a 'App::Origin'."""
    return is_derived_from(obj, 'App::Origin')


def is_group(obj: DO) -> bool:
    """Return True if the object is a 'App::DocumentObjectGroup'."""
    return is_derived_from(obj, 'App::DocumentObjectGroup')


def is_container(obj: DO) -> bool:
    """Return True if the object can contain other objects."""
    return is_part(obj) or is_group(obj)


def is_link(obj: DO) -> bool:
    """Return True if the object is a 'App::Link'."""
    return is_derived_from(obj, 'App::Link')

def is_assembly_from_assembly_wb(obj: DO) -> bool:
    """Return True if the object is a 'Assembly::AssemblyObject'."""
    return is_derived_from(obj, 'Assembly::AssemblyObject')

def is_link_to_assembly_from_assembly_wb(obj: DO) -> bool:
    """Return True if the object is a 'Assembly::AssemblyLink'."""
    return is_derived_from(obj, 'Assembly::AssemblyLink')

def is_join_from_assembly_wb(obj: DO) -> bool:
    """Return True if the object is a Joint from default assembly WB."""
    return is_derived_from(obj, 'App::FeaturePython') and hasattr(obj, 'JointType')

def is_grounded_join_from_assembly_wb(obj: DO) -> bool:
    """Return True if the object is a Grounded Joint from default assembly WB."""
    return is_derived_from(obj, 'App::FeaturePython') and hasattr(obj, 'ObjectToGround')

def is_selection_object(obj: DO) -> bool:
    """Return True if the object is a 'Gui::SelectionObject'."""
    return is_derived_from(obj, 'Gui::SelectionObject', check_instance_doc_obj = False)


def get_linked_obj(obj: DO, recursive=True) -> Optional[DO]:
    """Return the linked object or the object itself."""

    if recursive and is_link(obj):
        return get_linked_obj(obj.LinkedObject, recursive)
    else:
        if is_link(obj):
            return obj.LinkedObject
        else:
            return obj


def first_object_with_volume(obj: DO) -> Optional[DO]:
    """Return the first object with positive volume.

    Return the first object with positive volume from part, body, or link
    (deepest linked body or body in part).
    Return None if no child with volume is found.

    """
    linked_obj = get_linked_obj(obj)  # Deepest linked obj.

    return first_object_with_volume_in_deepest_part(linked_obj)


def first_object_with_volume_in_deepest_part(obj):
    if is_part(obj):
        try:
            for part_member in obj.Group:
                if is_part(part_member):
                    return first_object_with_volume_in_deepest_part(part_member)
                elif volume_mm3(part_member) > 0.0:
                    return part_member
        except KeyError:
            # error('Part - ', linked_obj.Label, ' - ', linked_obj.Label, ' - has not solid object')
            pass

    if volume_mm3(obj) > 0.0:
        return obj

    return None



def is_lcs(obj: DO) -> bool:
    """Return True if the object is a 'PartDesign::CoordinateSystem'."""
    return is_derived_from(obj, 'PartDesign::CoordinateSystem') or is_derived_from(obj, 'Part::LocalCoordinateSystem')


def has_placement(obj: DO) -> bool:
    """Return True if obj has a Placement."""
    return (
        hasattr(obj, 'Placement')
        and isinstance(obj.Placement, fc.Placement)
    )


def is_same_placement(
        p1: fc.Placement,
        p2: fc.Placement,
        trans_tol: float = 1e-6,
        rot_tol: float = 1e-7,
) -> bool:
    """Return True if both placements represent the same transform."""
    return (
        p2.Base.isEqual(p1.Base, trans_tol)
        and p2.Rotation.isSame(p1.Rotation, rot_tol)
    )


def make_group(
        doc_or_group: [fc.Document | DO],
        name: str,
        visible: bool = True,
) -> DO:
    """Create or retrieve a group."""
    if is_group(doc_or_group):
        doc = doc_or_group.Document
    else:
        doc = doc_or_group
    candidates = doc.getObjectsByLabel(name)
    existing_group = candidates[0] if candidates else None
    if existing_group and is_group(existing_group):
        return existing_group
    group = doc.addObject('App::DocumentObjectGroup', name)
    group.Label = name
    if is_group(doc_or_group):
        doc_or_group.addObject(group)
    if hasattr(group, 'Visibility'):
        group.Visibility = visible
    return group


def add_object(
        container: [fc.Document | DO],
        type_: str,
        name: str,
) -> DO:
    """Create a new object into the container.

    The object's label will be set `name` but, according to your settings in
    FreeCAD, the label will not be set if there's already an object with that
    Label. The object's name might be also different if FreeCAD decides so.

    """
    if is_container(container):
        doc = container.Document
    else:
        doc = container
    if not isinstance(doc, fc.Document):
        raise RuntimeError('First argument is not a Document, a Group, or a Part')
    obj = doc.addObject(type_, name)
    obj.Label = name
    if is_container(container):
        container.addObject(obj)
    return obj


def get_leafs_and_subnames(obj: DO) -> list[tuple[DO, str]]:
    """Return all leaf subobjects and their path.

    Return a list of (object, path), where path (also called subname) can be
    used to retrieve the physical placement of the object, for example with
    `obj.getSubObject(path)`.

    Parameters
    ----------

    - obj: a FreeCAD object that has the attribute `getSubObjects()`.
           If the object doesn't have `getSubObjects()`, it's considered a leaf
           and (obj, '') is returned.

    """
    def get_subobjects_recursive(
            obj: DO,
            subname: str,
    ) -> list[tuple[DO, str]]:
        if (not hasattr(obj, 'getSubObjects')) or (not obj.getSubObjects()):
            # A leaf node.
            return [(obj, subname)]
        outlist: list[tuple[DO, str]] = []
        subnames = obj.getSubObjects()
        for name in subnames:
            o = obj.getSubObjectList(name)[-1]
            outlist += get_subobjects_recursive(o, f'{subname}{name}')

        return outlist

    return get_subobjects_recursive(obj, '')

def get_objs_from_selection_objs(obj_list_or_selection_obj_list_or_mix):
    objects = []
    for o in obj_list_or_selection_obj_list_or_mix:
        if hasattr(o, 'Object'):
            objects.append(o.Object)
        else:
            objects.append(o)
    return objects

def parse_freecad_path(path: str | tuple, doc: Optional[Any]) -> Dict[str, Any]:
    """
    Parse a FreeCAD object path and determine object type through API verification.
    
    Args:
        path (str): The FreeCAD path string (e.g., "Body.LCS.X")
        doc (FreeCAD.Document, optional): Required for type verification.
    
    Returns:
        dict: Parsed path information.
    """
    
    # -------------------------------------------------------------------------
    # Helper: Check if part is geometry token
    # -------------------------------------------------------------------------
    def is_geometry_token(part: str) -> bool:
        prefixes = ['Face', 'Edge', 'Vertex']
        for prefix in prefixes:
            if part.startswith(prefix):
                suffix = part[len(prefix):]
                if suffix.isdigit():
                    return True
        return False
    
    # -------------------------------------------------------------------------
    # Helper: Extract geometry type and index
    # -------------------------------------------------------------------------
    def extract_geometry(part: str) -> Tuple[Optional[str], Optional[int]]:
        if part.startswith('Face') and part[4:].isdigit():
            return 'Face', int(part[4:])
        elif part.startswith('Edge') and part[4:].isdigit():
            return 'Edge', int(part[4:])
        elif part.startswith('Vertex') and part[6:].isdigit():
            return 'Vertex', int(part[6:])
        return None, None
    
    # -------------------------------------------------------------------------
    # Helper: Navigate object hierarchy
    # -------------------------------------------------------------------------
    def get_object(base_name: str, sub_path: List[str]) -> Optional[Any]:
        """
        Navigate through FreeCAD object hierarchy.
        Handles the case where getSubObject returns Placement instead of object.
        """
        
        # Step 1: Get base object
        obj = doc.getObject(base_name)
        if not obj:
            return None
        
        # Step 2: If sub_path is empty, return base object
        if not sub_path:
            return obj
        
        # Step 3: Try to find the target object
        # Priority 1: Search directly in document (most reliable for datums)
        # target_name = sub_path[-1]
        # target_obj = doc.getObject(target_name)
        # if target_obj:
        #     return target_obj
        
        for target_name in reversed(sub_path):
            target_obj = doc.getObject(target_name)
            if target_obj:
                return target_obj

        # Priority 2: Try getSubObject with different retType values
        for ret_type in [3, 2, 0, None]:
            try:
                if ret_type is None:
                    sub_obj = obj.getSubObject(target_name)
                else:
                    sub_obj = obj.getSubObject(target_name, retType=ret_type)
                
                # Check if we got an actual object (not Placement)
                if sub_obj and not isinstance(sub_obj, fc.Placement) and not isinstance(sub_obj, tuple):
                    return sub_obj
            except:
                continue
        
        # Priority 3: Search in OutList (direct children)
        for child in obj.OutList:
            if child.Name == target_name or child.Label == target_name:
                return child
        
        return None

    # -------------------------------------------------------------------------
    # Helper: Check object type
    # -------------------------------------------------------------------------
    def check_object_type(base_name: str, sub_path: List[str]) -> Tuple[bool, Optional[str], Optional[Any]]:
        obj = get_object(base_name, sub_path)
        if not obj:
            return False, None, None
        
        for type_id, name in DATUM_TYPES.items():
            if obj.isDerivedFrom(type_id):
                return True, name, obj
        
        return False, None, obj
    
    # -------------------------------------------------------------------------
    # Helper: Empty result
    # -------------------------------------------------------------------------
    def empty_result() -> Dict[str, Any]:
        return {
            'base_name': '',
            'sub_path': [],
            'sub_path_str': '',
            'final_part': '',
            'is_geometry': False,
            'geometry_type': None,
            'geometry_index': None,
            'is_datum': False,
            'datum_type': None,
            'datum_feature': None,
            'object': None
        }
    
    # =========================================================================
    # MAIN LOGIC
    # =========================================================================
    
    if isinstance(path, tuple):
        path = path[0] if len(path) else ''

    parts = path.split('.')
    if len(parts) < 1:
        return empty_result()
    
    result = {
        'base_name': parts[0],
        'sub_path': [],
        'sub_path_str': '',
        'final_part': parts[-1],
        'is_geometry': False,
        'geometry_type': None,
        'geometry_index': None,
        'is_datum': False,
        'datum_type': None,
        'datum_feature': None,
        'object': None
    }
    
    if not doc:
        return result
    
    # -------------------------------------------------------------------------
    # STEP 1: Determine sub_path BEFORE checking type
    # -------------------------------------------------------------------------
    
    # Case 1: Last part is geometry (Face5, Edge10, Vertex3)
    if is_geometry_token(result['final_part']):
        geom_type, geom_index = extract_geometry(result['final_part'])
        result['is_geometry'] = True
        result['geometry_type'] = geom_type
        result['geometry_index'] = geom_index
        result['sub_path'] = parts[1:-1]  # Exclude geometry token
    
    # Case 2: Last part is a datum feature (X, Y, Z, XY, XZ, YZ)
    elif result['final_part'] in ALL_DATUM_FEATURES:
        result['datum_feature'] = result['final_part']
        result['sub_path'] = parts[1:-1]  # Exclude feature token
    
    # Case 3: Last part is the object itself (LCS001, Sketch001, etc.)
    else:
        result['sub_path'] = parts[1:]  # Include last part
    
    # -------------------------------------------------------------------------
    # STEP 2: Get object and check its type
    # -------------------------------------------------------------------------
    
    is_datum, datum_type, obj = check_object_type(result['base_name'], result['sub_path'])
    result['is_datum'] = is_datum
    result['datum_type'] = datum_type
    result['object'] = obj
    
    # -------------------------------------------------------------------------
    # STEP 3: Validate datum_feature against detected type
    # -------------------------------------------------------------------------
    
    if result['is_datum'] and result['datum_type'] and result['datum_feature']:
        allowed = DATUM_FEATURES.get(result['datum_type'], [])
        if result['datum_feature'] not in allowed:
            result['datum_feature'] = None
    
    result['sub_path_str'] = '.'.join(result['sub_path'])
    return result

def get_selected_shape_object(selection_obj, return_linked_obj = True, doc = None):
    """
    Extracts the underlying shape object (e.g., Part::Box) from a SelectionObject,
    even if a sub-element like a face, edge, or vertex was selected.

    :param selection_obj: A SelectionObject obtained from Gui.Selection.getSelectionEx()
    :return: The Part::Feature object (or similar with a 'Shape' attribute), or None if not found
    """
    if not doc:
        doc = selection_obj.Document
    sub_names = selection_obj.SubElementNames  # e.g., ['camera_plate001.Box.Face2']

    # If no sub-elements are selected, return None
    if not sub_names:
        return None

    # Use the first sub-element name (extend logic if handling multiple selections)
    full_sub_name = sub_names[0]
    parsed_path = parse_freecad_path(full_sub_name, doc)


    # # Reconstruct the path to the actual shape object (without the sub-element suffix)
    obj_name = parsed_path['base_name']

    # Retrieve the object using the reconstructed path
    try:
        if parsed_path['object'] is not None and hasattr(parsed_path['object'], 'TypeId') and parsed_path['object'].TypeId != 'Part::TopoShape':
            shape_obj = parsed_path['object']
        else:
            shape_obj = doc.getObject(obj_name)

        # Ensure it's a valid shape-bearing object
        if shape_obj and hasattr(shape_obj, 'Shape'):
            if return_linked_obj and is_link(shape_obj):
                return shape_obj.getLinkedObject(True)
            return shape_obj
    except Exception:
        pass

    return None


def get_first_not_assembly(parsed_path, doc):  
    """Takes parsed path from parse_freecad_path() and return first not assemly link name in path"""  
    if is_link_to_assembly_from_assembly_wb(doc.getObject(parsed_path['base_name'])):
        for path in parsed_path['sub_path']:
            if not is_link_to_assembly_from_assembly_wb(doc.getObject(path)):  
                path_after = '.'.join(list(dropwhile(lambda x: x != path, parsed_path['sub_path'])))
                return (doc.getObject(path), path, path_after) 
            
        path_after = parsed_path['object'].Name
        return (parsed_path['object'], parsed_path['object'].Name, path_after)    
          
    else:
        
        path_after = '.'.join([parsed_path['base_name']] + parsed_path['sub_path'])
        return (doc.getObject(parsed_path['base_name']), parsed_path['base_name'], path_after) 
        

def get_first_not_assembly(obj_name_list: list) -> DO | None:
    """Return first FreeCAD not assembly"""
    link = None
    for obj_name in obj_name_list:
        obj = fc.ActiveDocument.getObject(obj_name)
        if not is_link_to_assembly_from_assembly_wb(obj) and not is_assembly_from_assembly_wb(obj):
            link = obj
            break

    return link
        

def get_local_path_in_external_assembly(reference, doc):
    """FreeCAD path of element of Assembly from default Assembly WB.
    Resolve local reference by external reference assemble3.object3.face1 -> object2.face1 (in other external assembly)"""
    path = parse_freecad_path(reference, doc)
    
    r1_obj0_link = doc.getObject(path['base_name'])
    if is_link_to_assembly_from_assembly_wb(r1_obj0_link):
        # exclude outer assembly
        parts = reference.split('.')
        remaining_parts = parts[1:]
        result_path = '.'.join(remaining_parts)
        return get_local_path_in_external_assembly(result_path, doc)
    else:
        r_path_parts = reference.split('.')
        r_obj_link = doc.getObject(r_path_parts[0])
        if is_link(r_obj_link):
            r_obj_link = r_obj_link.LinkedObject
        r1_local_reference_in_external_assembly = '.'.join([r_obj_link.Name, '.'.join(r_path_parts[2:])])        
        return r1_local_reference_in_external_assembly


def validate_types(
        objects: DOList,
        types: list[str],
        respect_order: bool | list[bool] = False,
        respect_count: bool = False,
) -> DOList:
    """Sort objects by required types.

    Return a list of objects sorted by the order in `types`.
    If `respect_order` is True, the required type must be in the same order as
    the objects in the input list. If `respect_order` is a list of booleans, it
    must have the same length as `types` and the strict order is only required
    if the corresponding boolean is True.
    Raises a RuntimeError if a listed type has no appropriate object in the
    input list.

    If 'respect_order' is False and 'respect_count' is True then
    objects order will not controlled but count will.

    """

    objects = get_objs_from_selection_objs(objects)
    
    if len(objects) < len(types):
        raise RuntimeError('More types required that the number of objects')
    if respect_count and len(objects) > len(types):
        error_text = 'More objects is selected than required'
        message(error_text, gui=True)        
        raise RuntimeError(error_text)
    if isinstance(respect_order, bool):
        respect_order = [respect_order] * len(types)
    if len(respect_order) != len(types):
        raise RuntimeError(
            '`respect_order` must be a boolean or a'
            ' list of booleans with the same length as `types`',
        )
    if not true_then_false(respect_order):
        raise RuntimeError(
            '`respect_order` must be a list of booleans with no'
            ' False after a True',
        )

    copy_of_objects = copy(objects)
    copy_of_types = copy(types)
    objects_of_precise_type: DOList = []
    indexes_of_any: list[int] = []
    for i_in_types, (type_, exact_position) in enumerate(zip(types, respect_order)):
        object_found = False
        any_type = (type_ in [None, 'any', 'Any'])
        i_in_objects = -1
        for j, o in enumerate(copy_of_objects):
            if object_found:
                # Indirectly, next `type_`.
                continue
            if any_type:
                indexes_of_any.append(i_in_types)
                copy_of_types.pop(0)
                object_found = True
                i_in_objects = j
                # Indirectly, next `type_`.
                continue
            if has_type(o, type_):
                objects_of_precise_type.append(o)
                copy_of_objects.remove(o)
                copy_of_types.pop(0)
                object_found = True
                i_in_objects = j
                # Indirectly, next `type_`.
                continue
        if not object_found:
            raise RuntimeError(f'No object of type "{type_}"')
        if (
            exact_position
            and (i_in_types != i_in_objects)
            and (not any_type)
        ):
            if hasattr(o, 'TypeId'):
                raise RuntimeError(
                    f'Object at position {i_in_objects + 1} is not'
                    f' of type "{type_}" but of type "{o.TypeId}"',
                )
            else:
                raise RuntimeError(
                    f'Object at position {i_in_objects + 1} is not'
                    f' of type "{type_}"',
                )
    outlist: DOList = []
    for i in range(len(types)):
        if i in indexes_of_any:
            outlist.append(copy_of_objects.pop(0))
        else:
            outlist.append(objects_of_precise_type.pop(0))
    return outlist


def get_included_files(obj: DO) -> list[fc.Document]:
    """Return the list of files included in the object.

    Return the list of files included in the object, possibly including
    `obj.Document`.

    """
    docs: list[fc.Document] = []
    for subobj, subname in get_leafs_and_subnames(obj):
        if not hasattr(subobj, 'Document'):
            continue
        if not is_link(subobj):
            continue
        if subobj.Document not in docs:
            docs.append(subobj.Document)
    return docs


def includes_external_files(obj: DO) -> bool:
    """Return True if the object includes external files."""
    included_files = get_included_files(obj)
    return (len(included_files) > 0) and (obj.Document not in included_files)


class ProxyBase(ABC):
    """A base class for proxies of dynamic (scripted) objects in FreeCAD."""

    def __init__(self, object_name: str, properties: list[str]):
        # Name of the attribute being the FreeCAD object.
        self._object_name: str = object_name

        # List of properties that the FreeCAD object must have to be ready to
        # execute.
        self._properties: list[str] = properties

    def is_execute_ready(self, debug=False) -> bool:
        """Return True if the object and all properties are defined.

        Return True if `self` has the attribute `self._object_name` and
        `self._object_name` has all attributes given in `self._properties`.

        If `debug` is True, print a warning if the object is missing or the
        name of the missing property.

        """
        if not hasattr(self, '_object_name'):
            if debug:
                warn(tr('Attribute "_object_name" not found in `self`'))
            return False
        try:
            obj = getattr(self, self._object_name)
        except AttributeError:
            if debug:
                warn(tr('Attribute "{0}" not found in `self`').format(self._object_name))
            return False
        for p in self._properties:
            if not hasattr(obj, p):
                if debug:
                    warn(tr('Attribute "{0}" not found in "self.{1}"').format(p, self._object_name))
                return False
        return True

    def update_prop(
            self,
            prop: str,
            value: Any,
            tolerance: float | None = None,
            debug=False,
    ) -> None:
        """Update a property of the object if needed."""
        if not hasattr(self, '_object_name'):
            if debug:
                warn(tr('Attribute "_object_name" not found in `self`'))
            return
        try:
            obj = getattr(self, self._object_name)
        except AttributeError:
            if debug:
                warn(tr('Attribute "{0}" not found in `self`').format(self._object_name))
            return
        if not hasattr(obj, prop):
            if debug:
                warn(tr('Attribute "{0}" not found in "self.{1}"').format(prop, self._object_name))
            return
        old_value = getattr(obj, prop)
        if old_value != value:
            if debug:
                # Get the name from the object or from `obj.Object` if `obj` is
                # a view object.
                name = f'{obj.Name}' if hasattr(obj, 'Name') else f'{obj.Object.Name}'
                label = f'{obj.Label}' if hasattr(obj, 'Label') else f'{obj.Object.Label}'
                message(tr('{0}.{1} = {2:.15f} was {3:.15f} ({4})').format(name, prop, value, old_value, label))
            if type(old_value) is float:
                if (
                        (tolerance is None)
                        or (abs(old_value - value) > tolerance)
                ):
                    setattr(obj, prop, value)
            else:
                setattr(obj, prop, value)


def convert_units(
        value: float,
        from_: str,
        to_: str,
) -> float:
    """Convert a value from one unit to another.

    >>> convert_units(1, 'm', 'mm')
    1000.0
    >>> convert_units(90, 'deg', 'rad')
    1.5707963267948966
    """
    # As of 2023-08-31 (0.21.1.33694) `float` must be used as workaround
    # Cf. https://forum.freecad.org/viewtopic.php?t=82905.
    return float(fc.Units.Quantity(value, from_).getValueAs(to_))


def quantity_as(
        q: fc.Units.Quantity,
        to_: str,
) -> float:
    """Convert a quantity to another unit.

    >>> convert_quantity(fc.Units.Quantity('1 m'), 'mm')
    1000.0
    >>> convert_quantity(fc.Units.Quantity('90 deg'), 'rad')
    1.5707963267948966

    """
    # As of 2023-08-31 (0.21.1.33694) `float` must be used as workaround
    # Cf. https://forum.freecad.org/viewtopic.php?t=82905.
    return float(q.getValueAs(to_))


def unit_type(
        v: [str | fc.Units.Quantity],
) -> str:
    """Return the unit type of a value.

    return fc.Units.Quantity(v).Unit.Type, e.g. Length, Angle, etc.

    >>> unit_type('1 mm')
    Length
    >>> unit_type('m')
    Length
    >>> unit_type('deg')
    Angle
    >>> unit_type(fc.Units.Quantity('mm*mm'))
    Area

    """
    return fc.Units.Quantity(v).Unit.Type


@dataclass
class Material:
    """A class to store material data."""
    # Absolute path to the material card (*.FCMat).
    card_path: str
    material_name: Optional[str] = None
    density: Optional[fc.Units.Quantity] = None


def getFreeCADversion():
    # Get FreeCAD version: fc.Version() returns something like ['1', '0', '0', '1.0.0']
    fc_version = fc.Version()
    try:
        major = int(fc_version[0])
        minor = int(fc_version[1])
    except:
        major = 0
        minor = 0
    return major, minor


def material_from_material_editor(
        card_path: str,
) -> Material:
    """Return the material data from the Material Editor

    Return the material data from the Material Editor
    (FEM -> Model -> Materials -> Material Editor).

    """
    material = Material(card_path)
    material.card_path = card_path
    from freecad.cross.vendor.fc_material_editor import MaterialEditor as MaterialEditor_1_1
    import MaterialEditor

    major, minor = getFreeCADversion()
    if (major, minor) >= (1, 1):
        material_editor = MaterialEditor_1_1.MaterialEditor(card_path=card_path)
    else:
        material_editor = MaterialEditor.MaterialEditor(card_path=card_path)

    try:
        divider = 'Material/Resources/Materials/'
        first_key = next(iter(material_editor.cards))
        fragments = first_key.split(divider)
        local_system_path_prefix = fragments[0]
        

        fragments = material_editor.card_path.split(divider)
        card_path_postfix = fragments[-1]
        local_system_card_path = local_system_path_prefix + divider + card_path_postfix

        material.material_name = material_editor.cards[local_system_card_path]
        material.density = fc.Units.Quantity(
                material_editor.materials[local_system_card_path]['Density'],
        )
    except (KeyError, AttributeError):
        material.material_name = None
        material.density = None
    return material


def material_from_object(
        obj: Optional[fc.DocumentObject],
) -> Material:
    """Return the material of a link or a robot.

    Use the material card when the object has a readable one. Otherwise fall
    back to the ``MaterialDensity`` property, so a density set without a card
    (e.g. ``set_material(density=...)`` from the MCP tools) is used directly
    to calculate the mass and the inertia.

    ``material.density`` is ``None`` and ``material.material_name`` is ``None``
    only when the object has neither a readable card nor a positive density.
    """
    card_path = ''
    density_text = ''
    card_name = ''
    if obj is not None:
        card_path = str(getattr(obj, 'MaterialCardPath', '') or '')
        density_text = str(getattr(obj, 'MaterialDensity', '') or '')
        card_name = str(getattr(obj, 'MaterialCardName', '') or '')

    material = Material(card_path)
    if card_path:
        try:
            material = material_from_material_editor(card_path)
        except Exception:  # noqa: BLE001 - unreadable card: use the density.
            material = Material(card_path)
    if material.density is not None:
        return material

    # No usable card: use the density set on the object itself.
    if not density_text:
        return material
    try:
        density = fc.Units.Quantity(density_text)
    except Exception:  # noqa: BLE001 - unparsable density, keep it unset.
        return material
    if density.Value <= 0.0:
        return material
    material.density = density
    material.material_name = card_name or f'Density {density_text}'
    return material


def fc_matrix_to_numpy(matrix: fc.Matrix):
    """
    Converts a FreeCAD matrix to a numpy array

    Args:
        matrix (Base.Matrix): Matrix from FreeCAD

    Returns:
        np.ndarray: Matrix as a numpy array
    """
    # Extract the components of the inertia matrix
    Ixx, Ixy, Ixz = matrix.A11, matrix.A12, matrix.A13
    Iyx, Iyy, Iyz = matrix.A21, matrix.A22, matrix.A23
    Izx, Izy, Izz = matrix.A31, matrix.A32, matrix.A33

    # Create a numpy array from the inertia matrix components
    inertia_matrix = np.array([
        [Ixx, Ixy, Ixz],
        [Iyx, Iyy, Iyz],
        [Izx, Izy, Izz],
    ])

    return inertia_matrix


def numpy_to_fc_matrix(np_array):
    """
    Converts a numpy array to a FreeCAD matrix

    Args:
        np_array (np.ndarray): Matrix as a numpy array

    Returns:
        Base.Matrix: Matrix as a FreeCAD Base.Matrix object
    """
    # Check if the input is a 3x3 numpy array
    if np_array.shape!= (3, 3):
        raise ValueError("Input must be a 3x3 numpy array")

    # Create a new Base.Matrix object
    matrix = fc.Matrix()

    # Set the components of the matrix
    matrix.A11, matrix.A12, matrix.A13 = np_array[0, 0], np_array[0, 1], np_array[0, 2]
    matrix.A21, matrix.A22, matrix.A23 = np_array[1, 0], np_array[1, 1], np_array[1, 2]
    matrix.A31, matrix.A32, matrix.A33 = np_array[2, 0], np_array[2, 1], np_array[2, 2]

    return matrix


def parallel_axis_theorem(m, r, I):
    """
    Apply the parallel axis theorem to the inertia tensor.

    Parameters:
    m (float): Mass of the body.
    r (numpy.array): Radius vector from the new reference point to the old reference point.
    I (numpy.array): Inertia tensor relative to the old reference point.

    Returns:
    numpy.array: Inertia tensor relative to the new reference point.
    """
    E = np.eye(3)  # Identity matrix
    r_outer = np.outer(r, r)  # Outer product of r with itself
    I = fc_matrix_to_numpy(I)
    I_new = I + m * (np.linalg.norm(r)**2 * E - r_outer)
    return numpy_to_fc_matrix(I_new)


def matrix_of_inertia(
        obj: Optional[fc.DocumentObject],
) -> Optional[fc.Matrix]:
    """Return the matrix of inertia of the given object assuming a density of 1."""
    try:
        return obj.Shape.MatrixOfInertia
    except (AttributeError, IndexError, RuntimeError):
        pass
    try:
        check_solid_exist = obj.Shape.Solids[0]
        commonMatrixOfInertia = fc.Matrix()
        for solid in obj.Shape.Solids:
            if solid.Volume > 0.0:
                r = solid.CenterOfGravity - obj.Shape.CenterOfGravity
                commonMatrixOfInertia += parallel_axis_theorem(solid.Volume, r, solid.MatrixOfInertia)
        return commonMatrixOfInertia
    except (AttributeError, IndexError, RuntimeError):
        try:
            check_shell_exist = obj.Shape.Shells[0]
            commonMatrixOfInertia = fc.Matrix()
            for shell in obj.Shape.Shells:
                if shell.Volume > 0.0:
                    r = shell.CenterOfGravity - obj.Shape.CenterOfGravity
                    commonMatrixOfInertia += parallel_axis_theorem(shell.Volume, r, shell.MatrixOfInertia)
            return commonMatrixOfInertia
        except (AttributeError, IndexError, RuntimeError):  
            pass
    return None


def correct_matrix_of_inertia(
        matrix_of_inertia: fc.Matrix,
        volume_mm3: float,
        mass: float,
) -> fc.Matrix:
    # convert matrix of inertia considering mass

    # Looks freecad uses mass = volume and therefore default density is 1
    # my formula for correction of matrix_of_inertia is:
    # matrix_of_inertia / volume (because it equal mass) * real_mass

    # Formula works but with wrong scale. I entered this ratio for correct scale.
    # If you can rewrite formula without ratio do plz.
    ratio_for_correct_scale = 1 / 1e6
    # Implementation note fc.Matrix doesn't support division by a scalar.
    return matrix_of_inertia * mass * (1.0 / volume_mm3) * ratio_for_correct_scale


def volume_mm3(
        obj: Optional[fc.DocumentObject],
) -> Optional[float]:
    """Return the volume of the given object in mm³."""
    try:
        if obj.TypeId == 'PartDesign::CoordinateSystem':
            return 0
    except (AttributeError, IndexError, RuntimeError):
        pass

    try:
        return obj.Shape.Volume
    except (AttributeError, IndexError, RuntimeError):
        pass

    try:
        return obj.Shape.Solids[0].Volume
    except (AttributeError, IndexError, RuntimeError):
        pass

    return 0


def center_of_gravity_mm(
        obj: Optional[fc.DocumentObject],
) -> Optional[fc.Vector]:
    """Return the center of gravity (aka center of mass) of the object in mm."""
    try:
        return obj.Shape.CenterOfGravity
    except (AttributeError, IndexError, RuntimeError):
        pass
    try:
        return obj.Shape.Solids[0].CenterOfGravity
    except (AttributeError, IndexError, RuntimeError):
        pass
    return None


def lcs_attachmentsupport_name():
    """Return LCS AttachmentSupport method name dependent of FreeCAD version."""
    fc_version_info = fc.Version()
    fc_version_info[1]
    fc_version_info[2]
    if(int(fc_version_info[1]) < 22 and int(fc_version_info[0]) == 0):
        return 'Support'
    else:
        return 'AttachmentSupport'


def get_python_name() -> str:
    return 'python' + str(sys.version_info.major) + '.' + str(sys.version_info.minor)


def get_parents_names(obj: fc.DocumentObject) -> list[str]:
    """Get object parents names"""
    parents_names = []
    for parent, path in obj.Parents:
        name = parent.Name
        if name is None:
            name = 'None'
        parents_names = [name] + path.split('.')
        break
    return parents_names


def copy_obj_geometry(old_obj: DO, new_obj: DO, copy_compound_shape_for_part: bool = True) -> DO:
    """ Copy geometry properties from old object to new one"""
    if hasattr(old_obj, "Shape"):
        new_obj.Shape = old_obj.Shape
    elif hasattr(old_obj, "Mesh"):      # upgrade with wmayer thanks #http://forum.freecadweb.org/viewtopic.php?f=13&t=22331
        new_obj.Shape = old_obj.Mesh
    elif hasattr(old_obj, "Points"):
        new_obj.Shape = old_obj.Points
    elif copy_compound_shape_for_part and is_part(old_obj):
        # get compound shape for all objects inside Part
        new_obj.Shape = Part.getShape(old_obj)

    return new_obj


def get_compound(
        objs: list[DO],
        compound_placement: fc.Placement,
        compound_name: str,
        compound_el_name: str,
        zeroing_real_objs_placement: bool = False,
) -> Optional[DO]:
    """Make compound of objects and it`s nested bodies"""
    try:
        doc = objs[0].Document
    except:
        error(tr('Can`t get document for make compound of objects'))
        return None
    part_tmp = doc.addObject("App::Part", 'tmp_' + compound_name)
    part_tmp.Visibility = False
    for obj in objs:
        compound_el = doc.addObject("Part::Feature", compound_el_name)
        part_tmp.Visibility = False
        compound_el = copy_obj_geometry(obj, compound_el)
        if zeroing_real_objs_placement:
            compound_el.Placement = fc.Placement()
        part_tmp.addObject(compound_el)
    # make result compound of Part (inside it compounds of objs)
    compound = doc.addObject("Part::Feature", compound_name)
    compound.Visibility = False
    compound = copy_obj_geometry(part_tmp, compound)
    compound.Placement = compound_placement
    part_tmp.removeObjectsFromDocument()
    doc.removeObject(part_tmp.Name)
    return compound


def get_random_postfix(random_str_len:int = 6):

    return ''.join(random.choice(string.ascii_letters + string.digits) for _ in range(random_str_len))

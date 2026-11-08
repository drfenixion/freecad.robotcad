"""MCP tool implementations for the RobotCAD workbench.

Each tool is a plain Python function that operates on the active FreeCAD
document, unless it manages documents itself (``list_documents``,
``create_document``, ``set_active_document``, ``close_document``,
``move_objects_to_document``). Tools are registered with the MCP server in
``server.py``. All FreeCAD calls are executed on the main GUI thread via
``run_on_main_thread``.

Tools accept object identifiers as strings (``Name`` or ``Label``) and return
JSON-serializable dictionaries, except ``get_snapshot`` which returns MCP
content blocks (a text line plus an image).
"""

from __future__ import annotations

import base64
import functools
import hashlib
import json
import math
import os
import shutil
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator, Optional

import FreeCAD as fc
import FreeCADGui as fcgui

try:
    from PySide import QtGui  # FreeCAD's PySide
except ImportError:
    from PySide6 import QtGui

from ..controller_proxy import get_controllers_data, make_broadcaster, make_controller
from ..freecad_utils import is_link as is_freecad_link
from ..freecad_utils import is_lcs
from ..freecad_utils import suppress_console_warnings
from ..sensors.sensor_factory import make_sensor
from ..sensors.sensor_proxy import get_sensors_data
from ..freecadgui_utils import (
    createBoundBox,
    createBoundSphere,
    createBoundXAlignedCylinder,
    createBoundYAlignedCylinder,
    createBoundZAlignedCylinder,
    createCollisionCopyObj,
    refresh_objects_trees,
)
from ..joint_proxy import make_joint, make_robot_joint_filled, make_robot_joints_filled
from ..link_proxy import make_link, make_robot_links_filled
from ..robot_proxy import make_robot
from ..wb_gui_utils import createBoundObjects
from .. import wb_constants
from ..wb_utils import (
    get_parent_link_of_obj,
    has_cross_type,
    is_broadcaster,
    is_controller,
    is_joint,
    is_link,
    is_robot,
    is_sensor,
    is_sensor_joint,
    is_sensor_link,
    make_lcs_at_link_body,
    ros_name,
    rotate_origin,
    set_placement_fast,
    set_placement_sensor,
)
from .errors import as_anticipated_error
from .main_thread import run_on_main_thread

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _active_doc() -> fc.Document:
    doc = fc.activeDocument()
    if doc is None:
        raise RuntimeError('No active FreeCAD document. Create or open one first.')
    return doc


def _open_documents() -> list[fc.Document]:
    """Return every open document, sorted by ``Name``."""
    documents = list(fc.listDocuments().values())
    return sorted(documents, key=lambda doc: getattr(doc, 'Name', ''))


def _resolve_document(name: str = '') -> fc.Document:
    """Resolve an open document by ``Name`` (preferred) or ``Label``.

    An empty ``name`` returns the active document, so a tool can fall back to
    the document the agent is working with.
    """
    wanted = (name or '').strip()
    if not wanted:
        return _active_doc()
    documents = _open_documents()
    for doc in documents:
        if doc.Name == wanted:
            return doc
    matches = [doc for doc in documents if getattr(doc, 'Label', '') == wanted]
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        candidates = ', '.join(doc.Name for doc in matches)
        raise RuntimeError(
            f'Ambiguous document label "{wanted}". Candidates: {candidates}. '
            f'Use Name instead.',
        )
    available = ', '.join(doc.Name for doc in documents) or 'none'
    raise RuntimeError(
        f'Document "{wanted}" is not open. Open documents: {available}. '
        f'Use list_documents() to see them.',
    )


def _resolve_object_in(doc: fc.Document, name: str) -> fc.DocumentObject:
    """Resolve an object by Name or Label in the given document."""
    obj = doc.getObject(name)
    if obj is None:
        # Try by label.
        matches = doc.getObjectsByLabel(name)
        if len(matches) == 1:
            obj = matches[0]
        elif len(matches) > 1:
            candidates = ', '.join(o.Name for o in matches)
            raise RuntimeError(
                f'Ambiguous label "{name}". Candidates: {candidates}. Use Name instead.',
            )
    if obj is None:
        raise RuntimeError(f'Object "{name}" not found in document "{doc.Name}".')
    return obj


def _resolve_object(name: str) -> fc.DocumentObject:
    """Resolve an object by Name or Label in the active document."""
    return _resolve_object_in(_active_doc(), name)


def _resolve_robot(name: str) -> fc.DocumentObject:
    obj = _resolve_object(name)
    if not is_robot(obj):
        raise RuntimeError(f'Object "{name}" is not a Cross::Robot.')
    return obj


def _resolve_link(name: str) -> fc.DocumentObject:
    obj = _resolve_object(name)
    if not is_link(obj):
        raise RuntimeError(f'Object "{name}" is not a Cross::Link.')
    return obj


def _resolve_joint(name: str) -> fc.DocumentObject:
    obj = _resolve_object(name)
    if not is_joint(obj):
        raise RuntimeError(f'Object "{name}" is not a Cross::Joint.')
    return obj


def _placement_to_dict(placement: fc.Placement) -> dict[str, Any]:
    base = placement.Base
    rot = placement.Rotation
    # ``Base.Rotation`` has no ``Q0``..``Q3`` attributes; the quaternion is
    # available as ``Rotation.Q``, a tuple ``(q0, q1, q2, q3)``.
    q0, q1, q2, q3 = rot.Q
    return {
        'x': base.x,
        'y': base.y,
        'z': base.z,
        'q0': q0,
        'q1': q1,
        'q2': q2,
        'q3': q3,
    }


def _obj_basic_info(obj: fc.DocumentObject) -> dict[str, Any]:
    info: dict[str, Any] = {
        'Name': _obj_name(obj),
        'Label': getattr(obj, 'Label', ''),
        'TypeId': getattr(obj, 'TypeId', ''),
    }
    if hasattr(obj, 'Placement'):
        try:
            info['Placement'] = _placement_to_dict(obj.Placement)
        except Exception:  # noqa: BLE001 - a deleted object has no placement.
            pass
    return info


@contextmanager
def _transaction(doc: fc.Document, label: str) -> Iterator[None]:
    """Context manager for a FreeCAD transaction."""
    doc.openTransaction(label)
    try:
        yield
    except Exception:
        doc.abortTransaction()
        raise
    else:
        doc.commitTransaction()
        doc.recompute()


# ---------------------------------------------------------------------------
# Creation tools
# ---------------------------------------------------------------------------


def _doc_info(doc: fc.Document) -> dict[str, Any]:
    """Return basic information about a document."""
    return {
        'Name': doc.Name,
        'Label': doc.Label,
        'Active': doc is fc.activeDocument(),
    }


def _activate_document(doc: fc.Document) -> None:
    """Make ``doc`` the active App *and* Gui document.

    ``fc.setActiveDocument()`` only switches the App-level document. A GUI
    build also needs ``Gui.activeDocument()``, otherwise the 3D view still
    shows the previous (or no) document and ``get_snapshot`` / selection
    helpers operate on the wrong one.
    """
    fc.setActiveDocument(doc.Name)
    if not getattr(fc, 'GuiUp', False):
        return
    try:
        import FreeCADGui as fcgui
    except ImportError:  # noqa: BLE001 - console-only build.
        return
    gui_doc = fcgui.getDocument(doc.Name)
    if gui_doc is None:
        # Creating the GUI document is what opens the 3D view for a document
        # created from Python; it is available in every GUI build.
        create_gui_document = getattr(fcgui, 'createDocument', None)
        if callable(create_gui_document):
            gui_doc = create_gui_document(doc.Name)
    if gui_doc is not None:
        fcgui.ActiveDocument = gui_doc


def create_document(name: str = 'Unnamed') -> dict[str, Any]:
    """Create a new document and make it active. Required if none is active.

    Create the project document first (named after the project); every
    GenCAD-generated part is materialized into it.
    """

    def _impl() -> dict[str, Any]:
        wanted = (name or '').strip() or 'Unnamed'
        for open_doc in _open_documents():
            if open_doc.Name == wanted or getattr(open_doc, 'Label', '') == wanted:
                _activate_document(open_doc)
                return _doc_info(open_doc)

        # Plain ``newDocument(name)``, i.e. exactly what works in the FreeCAD
        # console. Any failure is turned into a ``RuntimeError`` naming the
        # exception class: FreeCAD raises exceptions with an empty message, and
        # an unexpected type would reach the agent as a bare
        # "Error executing tool create_document" with no reason at all.
        try:
            doc = fc.newDocument(wanted)
        except Exception as exc:  # noqa: BLE001 - re-raised with the reason.
            raise RuntimeError(
                f'Could not create the FreeCAD document "{wanted}": '
                f'{type(exc).__name__}: {exc}',
            ) from exc

        if doc is None:
            raise RuntimeError(
                f'FreeCAD returned no document for "{wanted}": nothing was '
                f'created. Create one with File > New and call list_documents().',
            )

        # ``newDocument(name)`` may return a document with a different Name
        # (sanitized, or "<name>001" on a collision): keep the requested name
        # visible on the Label and activate what was actually created.
        if getattr(doc, 'Name', '') != wanted:
            try:
                doc.Label = wanted
            except Exception:  # noqa: BLE001 - label is cosmetic.
                pass
        _activate_document(doc)
        return _doc_info(doc)

    return run_on_main_thread(_impl)


def _document_object_labels(doc: fc.Document, limit: int = 100) -> list[str]:
    """Return the Labels of the objects of ``doc`` (capped at ``limit``)."""
    objects = list(getattr(doc, 'Objects', []) or [])
    labels: list[str] = []
    for obj in objects[:limit]:
        label = getattr(obj, 'Label', '') or getattr(obj, 'Name', '')
        if label:
            labels.append(label)
    if len(objects) > limit:
        labels.append(f'... ({len(objects) - limit} more)')
    return labels


def _document_summary(doc: fc.Document) -> dict[str, Any]:
    """Return a compact description of an open document."""
    info = _doc_info(doc)
    info['Objects'] = len(list(getattr(doc, 'Objects', []) or []))
    info['Modified'] = bool(getattr(doc, 'Modified', False))
    info['ObjectLabels'] = _document_object_labels(doc)
    return info


def list_documents() -> dict[str, Any]:
    """List every open document; ``active`` names the active one.

    Use it to find the project document and the temporary documents GenCAD
    leaves after ``create_model``/``modify_model``. Close a temporary document
    with ``close_document`` once its objects are in the project document.
    """

    def _impl() -> dict[str, Any]:
        active = fc.activeDocument()
        return {
            'active': getattr(active, 'Name', '') if active is not None else '',
            'documents': [_document_summary(doc) for doc in _open_documents()],
        }

    return run_on_main_thread(_impl)


def set_active_document(name: str) -> dict[str, Any]:
    """Make the document ``name`` the active one (Name preferred, else Label).

    Every other tool works on the ACTIVE document: use it to switch back to the
    project document after a generation. ``previous`` names the old active one.
    """

    def _impl() -> dict[str, Any]:
        doc = _resolve_document(name)
        previous = fc.activeDocument()
        previous_name = getattr(previous, 'Name', '') if previous is not None else ''
        if previous is not doc:
            _activate_document(doc)
        info = _document_summary(doc)
        info['previous'] = previous_name
        return info

    return run_on_main_thread(_impl)


def close_document(name: str, discard_changes: bool = False) -> dict[str, Any]:
    """Close an open document, discarding everything it still holds.

    Meant for the temporary documents GenCAD creates: move the objects you need
    into the project document with ``move_objects_to_document`` first.

    Closing without saving DELETES the content, so the call is guarded: when the
    document still holds objects (or unsaved changes) and ``discard_changes`` is
    False, the tool refuses and reports what would be lost. Call it again with
    ``discard_changes=True`` to confirm. An empty document closes unguarded.
    """

    wanted = (name or '').strip()
    if not wanted:
        raise RuntimeError('The "name" argument must name the document to close.')

    def _impl() -> dict[str, Any]:
        doc = _resolve_document(wanted)
        doc_name = doc.Name
        objects = list(getattr(doc, 'Objects', []) or [])
        labels = _document_object_labels(doc)
        modified = bool(getattr(doc, 'Modified', False))
        if (objects or modified) and not discard_changes:
            reason = 'has unsaved changes' if modified else 'still holds objects'
            raise RuntimeError(
                f'Document "{doc_name}" {reason} ({len(objects)} object(s)): '
                f'refusing to close it without confirmation, because closing '
                f'discards everything in it. Move what you need with '
                f'move_objects_to_document(object_labels, document=...) and then '
                f'call close_document("{doc_name}", discard_changes=True).',
            )
        # Mark it unmodified first, so FreeCAD does not ask to save it.
        try:
            doc.Modified = False
        except Exception:  # noqa: BLE001 - read-only on some builds.
            pass
        fc.closeDocument(doc_name)
        remaining = [other.Name for other in _open_documents()]
        if doc_name in remaining:
            raise RuntimeError(
                f'FreeCAD did not close "{doc_name}". '
                f'Open documents: {", ".join(remaining)}.',
            )
        active = fc.activeDocument()
        return {
            'closed': True,
            'document': doc_name,
            'saved': False,
            'discard_changes': bool(discard_changes),
            'discarded_objects': labels,
            'message': f'Document "{doc_name}" was closed WITHOUT saving.',
            'active': getattr(active, 'Name', '') if active is not None else '',
            'open_documents': remaining,
        }

    return run_on_main_thread(_impl)


def _obj_name(obj: Any) -> str:
    """Return ``obj.Name``, or ``''`` when the object no longer exists.

    FreeCAD raises ``ReferenceError`` -- NOT ``AttributeError`` -- when a
    wrapped C++ object has been deleted, so ``getattr(obj, 'Name', '')`` does
    not swallow it. A transfer inevitably meets deleted objects:
    ``removeObject`` deletes exactly ONE object (a deleted body leaves its
    features and its ``Origin`` behind, see ``_owned_children``), and every
    reference the tool still holds then turns into a ``ReferenceError`` that
    would abort the whole move instead of being skipped.
    """
    try:
        return obj.Name
    except Exception:  # noqa: BLE001 - deleted object, nothing to report.
        return ''


def _contained_objects(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return ``obj`` followed by every object nested in it (Group containers)."""
    collected: list[fc.DocumentObject] = [obj]
    index = 0
    while index < len(collected):
        current = collected[index]
        index += 1
        for child in list(getattr(current, 'Group', []) or []):
            if child is None:
                continue
            if any(child is item for item in collected):
                continue
            collected.append(child)
    return collected


def _owned_children(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the objects ``obj`` OWNS and that would be orphaned by its deletion.

    ``FreeCAD.Document.removeObject`` deletes exactly one object: it does not
    touch the objects that live inside it. Removing a ``PartDesign::Body``
    therefore leaves its sketches, pads, dress-ups and ``Origin`` references in
    the document, and removing an ``App::Part`` leaves every body it held. They
    lose their last ``InList`` parent and FreeCAD then shows them at the ROOT of
    the construction tree, next to the real top-level objects — the reason a
    deleted body's features "come back" at the tree root.

    Three properties make up the ownership:

    - ``Group`` — the exclusive containment used by ``App::Part``,
      ``App::DocumentObjectGroup``, ``PartDesign::Body`` (its whole feature
      chain, ``Tip`` included), ``App::Link``-less wrappers and the Cross
      containers (a link's generated ``real_...``/``vis_...`` elements, a
      robot's links/joints/controllers, a sensor bound to its parent). FreeCAD
      refuses to put one object into two ``Group``s, so the property describes
      ownership and not a mere reference;
    - ``Origin`` — the ``App::Origin`` of a body. Its datum features are NOT
      removed with the body but the body is the only owner of the origin in the
      normal case (a part is rebuilt from nothing, so nothing else references
      it).
    - ``OriginFeatures`` — the nine datum objects inside an ``App::Origin``.

    Not part of the ownership — and deliberately kept when the owner is deleted:

    - ``Real``/``Visual``/``Collision`` of a ``Cross::Link``. They are
      ``PropertyLinkListGlobal`` references to the link's geometry, often a
      wrapper shared with another link or parked in ``robot_parts``; freeing
      geometry is a deliberate action of its own (``Link.Real = []``), never a
      side effect of dropping the link.
    - ``Base``/``Profile``/``Support`` and every other ``PropertyLinkSub*``
      reference: the referenced feature lives in the owner's ``Group`` and is
      reached that way.
    - Anything that still has another ``InList`` parent of its own after the
      owner is gone: an object that belongs to a second container must survive,
      otherwise a shared element would disappear with the first part deleted.

    A reference that no longer resolves (a deleted object) raises
    ``ReferenceError`` on every property read, so each access is protected and a
    broken member is skipped instead of aborting the deletion.
    """
    children: list[fc.DocumentObject] = []
    try:
        group = list(getattr(obj, 'Group', []) or [])
    except Exception:  # noqa: BLE001 - deleted object, nothing to collect.
        group = []
    for child in group:
        if child is not None:
            children.append(child)
    try:
        origin = getattr(obj, 'Origin', None)
    except Exception:  # noqa: BLE001 - property without a value.
        origin = None
    if origin is not None:
        children.append(origin)
    try:
        datums = list(getattr(obj, 'OriginFeatures', []) or [])
    except Exception:  # noqa: BLE001 - property without a value.
        datums = []
    for datum in datums:
        if datum is not None:
            children.append(datum)
    return children


def _deletion_closure(
    doc: fc.Document,
    roots: list[fc.DocumentObject],
) -> tuple[list[fc.DocumentObject], list[fc.DocumentObject]]:
    """Return ``(cascade, kept)`` for deleting ``roots`` from ``doc``.

    ``cascade`` holds the objects the deleted roots OWN and that nothing else
    keeps in ``doc``; they are removed with the roots. ``kept`` holds the owned
    objects that another object still needs: they are left in place on purpose,
    because silently deleting them would break the survivor instead of cleaning
    the construction tree.

    "Another object needs it" is a reference from OUTSIDE the deleted subtree.
    Such a reference cannot be ownership, because ``Group`` is exclusive in
    FreeCAD (an object has at most one owning ``Group``); whatever points at a
    member from the outside is therefore a real dependency (``Link.Real``, a
    ``Body.BaseFeature``, a shape binder, ...) and the member must survive. A
    reference from INSIDE the subtree is not a reason to keep anything: when the
    whole subtree is deleted, those references disappear with it.

    The walk uses ``_owned_children`` (``Group`` + ``Origin`` +
    ``OriginFeatures``), not just ``Group``, because a ``PartDesign::Body``
    keeps its ``Origin`` outside its ``Group``: a ``Group``-only walk would miss
    the nine datum features of every deleted body.

    ``kept`` propagates down the subtree: when a body survives because another
    object depends on it, its features survive with their body instead of being
    deleted underneath it. The verdict is computed with a fixpoint over the
    collected members, and objects FreeCAD already deleted are skipped (reading
    their properties raises ``ReferenceError``).

    ``roots`` themselves are never ``kept``: they were explicitly requested, so
    a body that still sits in an ``App::Part`` is deleted and only its content
    is judged.
    """
    owned: list[fc.DocumentObject] = []
    queue = list(roots)
    while queue:
        current = queue.pop(0)
        if any(current is item for item in owned):
            continue
        owned.append(current)
        queue.extend(_owned_children(current))

    owned_ids = {id(member) for member in owned}
    root_ids = {id(root) for root in roots}

    def _external_dependents(member: fc.DocumentObject) -> list[fc.DocumentObject]:
        """Return the objects outside the subtree that reference ``member``."""
        try:
            parents = list(getattr(member, 'InList', []) or [])
        except Exception:  # noqa: BLE001 - deleted object.
            return []
        outside: list[fc.DocumentObject] = []
        for parent in parents:
            if parent is None or id(parent) in owned_ids:
                continue
            name = _obj_name(parent)
            if name and doc.getObject(name) is not None:
                outside.append(parent)
        return outside

    kept: list[fc.DocumentObject] = []
    kept_ids: set[int] = set()
    changed = True
    while changed:
        changed = False
        for member in owned:
            if id(member) in kept_ids or id(member) in root_ids:
                continue
            needed = bool(_external_dependents(member)) or any(
                id(parent) in kept_ids for parent in _owned_parents(owned, member)
            )
            if needed:
                kept.append(member)
                kept_ids.add(id(member))
                changed = True

    cascade = [member for member in owned if id(member) not in kept_ids]
    return cascade, kept


def _owned_parents(
    owned: list[fc.DocumentObject],
    member: fc.DocumentObject,
) -> list[fc.DocumentObject]:
    """Return the ``owned`` members that have ``member`` as a direct child."""
    parents: list[fc.DocumentObject] = []
    for candidate in owned:
        if candidate is member:
            continue
        if any(child is member for child in _owned_children(candidate)):
            parents.append(candidate)
    return parents


def _promote_to_body(obj: fc.DocumentObject) -> fc.DocumentObject:
    """Return the ``PartDesign::Body`` owning ``obj`` when it is a body feature.

    A feature (``Pad``, sketch, datum) is meaningless on its own and taking it
    out of its body would strip the body's ``Tip`` and break it in the source
    document, so such an object is replaced by its body. An object merely placed
    inside an ``App::Part`` is left as requested, so a single part can still be
    taken out of a wrapper.
    """
    for parent in list(getattr(obj, 'InList', []) or []):
        if parent.TypeId == 'PartDesign::Body':
            return parent
    return obj


#: Every property type that stores a reference to another object. The closure
#: below is built from the properties themselves and not from ``OutList``,
#: because a reference FreeCAD cannot resolve is silently left out of
#: ``OutList`` -- exactly the case a transfer has to survive.
_LINK_PROPERTY_TYPES = frozenset({
    'App::PropertyLink',
    'App::PropertyLinkChild',
    'App::PropertyLinkGlobal',
    'App::PropertyLinkHidden',
    'App::PropertyLinkList',
    'App::PropertyLinkListChild',
    'App::PropertyLinkListGlobal',
    'App::PropertyLinkListHidden',
    'App::PropertyLinkSub',
    'App::PropertyLinkSubChild',
    'App::PropertyLinkSubGlobal',
    'App::PropertyLinkSubHidden',
    'App::PropertyLinkSubList',
    'App::PropertyLinkSubListChild',
    'App::PropertyLinkSubListGlobal',
    'App::PropertyLinkSubListHidden',
})

#: Sub-element references (``(object, ['Edge1', ...])``) and their list variant.
_LINKSUB_LIST_TYPES = frozenset({
    'App::PropertyLinkSubList',
    'App::PropertyLinkSubListChild',
    'App::PropertyLinkSubListGlobal',
    'App::PropertyLinkSubListHidden',
})
_LINKSUB_TYPES = frozenset({
    'App::PropertyLinkSub',
    'App::PropertyLinkSubChild',
    'App::PropertyLinkSubGlobal',
    'App::PropertyLinkSubHidden',
}) | _LINKSUB_LIST_TYPES


def _iter_link_value(value: Any) -> Iterator[fc.DocumentObject]:
    """Yield every object stored in a link property value.

    A link property holds an object, an ``(object, [subelements])`` pair or a
    list of either, so the value is unwrapped recursively.
    """
    if value is None:
        return
    if isinstance(value, tuple):
        if len(value) == 2 and isinstance(value[1], (list, tuple, str)):
            if value[0] is not None:
                yield value[0]
            return
        for item in value:
            yield from _iter_link_value(item)
        return
    if isinstance(value, list):
        for item in value:
            yield from _iter_link_value(item)
        return
    yield value


def _linked_objects(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the objects ``obj`` references through any of its properties."""
    found: list[fc.DocumentObject] = []
    for prop in list(getattr(obj, 'PropertiesList', []) or []):
        try:
            type_id = obj.getTypeIdOfProperty(prop)
        except Exception:  # noqa: BLE001 - a property without a type id.
            continue
        if type_id not in _LINK_PROPERTY_TYPES:
            continue
        try:
            value = getattr(obj, prop)
        except Exception:  # noqa: BLE001 - a reference that cannot be read.
            continue
        for item in _iter_link_value(value):
            if item is not None and hasattr(item, 'Name'):
                found.append(item)
    return found


def _dependency_closure(objects: list[fc.DocumentObject]) -> list[fc.DocumentObject]:
    """Return ``objects`` plus every object they depend on, by identity.

    ``Group`` members, ``OutList`` links, every link property (hidden links
    such as a feature's ``_Body`` or a sketch's ``AttachmentSupport``
    included), a body's ``Tip`` and an ``Origin`` with its datum features are
    followed, so the result is a self-contained set: writing only these objects
    to disk loses no link and keeps the geometry identical.
    """
    collected: list[fc.DocumentObject] = []
    seen: set[int] = set()
    stack: list[Any] = list(objects)
    while stack:
        current = stack.pop()
        if current is None or id(current) in seen:
            continue
        seen.add(id(current))
        collected.append(current)
        stack.extend(list(getattr(current, 'Group', []) or []))
        stack.extend(list(getattr(current, 'OutList', []) or []))
        stack.extend(_linked_objects(current))
        tip = getattr(current, 'Tip', None)
        if tip is not None:
            stack.append(tip)
        origin = getattr(current, 'Origin', None)
        if origin is not None:
            stack.append(origin)
            stack.extend(list(getattr(origin, 'OriginFeatures', []) or []))
    return collected


def _map_copied_objects(
    staged_names: list[str],
    staged_types: list[str],
    new_names: list[str],
    target: fc.Document,
) -> dict[str, fc.DocumentObject]:
    """Map the Names of the staged objects onto the objects a merge created."""
    mapping: dict[str, fc.DocumentObject] = {}
    if len(new_names) == len(staged_names):
        for name, new_name in zip(staged_names, new_names):
            obj = target.getObject(new_name)
            if obj is not None:
                mapping[name] = obj
    if len(mapping) != len(staged_names):
        # A merge keeps the order of the file, so fall back to order matching
        # restricted to objects of the same type.
        mapping = {}
        remaining = [
            obj for obj in (target.getObject(name) for name in new_names)
            if obj is not None
        ]
        for name, type_id in zip(staged_names, staged_types):
            for index, candidate in enumerate(remaining):
                if candidate.TypeId == type_id:
                    mapping[name] = candidate
                    del remaining[index]
                    break
    missing = [name for name in staged_names if name not in mapping]
    if missing:
        raise RuntimeError(
            f'FreeCAD transferred {len(staged_names) - len(missing)} of '
            f'{len(staged_names)} object(s); missing {", ".join(missing[:5])}.',
        )
    return mapping


#: Object types that carry no geometry of their own. A container or a datum
#: has a null ``Shape`` by design, which must not be reported as a problem.
_GEOMETRY_FREE_TYPES = frozenset({
    'App::DocumentObjectGroup',
    'App::Line',
    'App::Origin',
    'App::Part',
    'App::Plane',
    'App::Point',
    'PartDesign::Plane',
    'PartDesign::Line',
    'PartDesign::Point',
    'PartDesign::CoordinateSystem',
})


def _object_health(obj: fc.DocumentObject) -> Optional[dict[str, Any]]:
    """Return a verdict on the recomputed geometry of ``obj`` and its children.

    A copy can arrive with a feature that FreeCAD cannot recompute (the usual
    cause: the generating code produced a failing ``Fillet``/``Pocket``). The
    shape is then missing or empty and every downstream tool (link, collision,
    meshing) silently works on nothing, so the state is reported instead:
    ``{'ok': bool, 'problems': [...], 'state': [...]}``.

    ``None`` means the object has neither a shape nor a state (a plain group
    entry, a robot link), so there is nothing to judge.
    """
    state = {str(item) for item in (getattr(obj, 'State', None) or [])}
    if not hasattr(obj, 'Shape') and not state:
        return None
    problems: list[str] = []
    for marker in ('Invalid', 'Error'):
        if marker in state:
            problems.append(f'state {marker}')
    tip = getattr(obj, 'Tip', None)
    if tip is not None:
        tip_name = _obj_name(tip) or '?'
        tip_state = {str(item) for item in (getattr(tip, 'State', None) or [])}
        bad_tip = sorted(tip_state & {'Invalid', 'Error'})
        if bad_tip:
            problems.append(f'tip "{tip_name}": {", ".join(bad_tip)}')
        tip_shape = getattr(tip, 'Shape', None)
        if tip_shape is not None and tip_shape.isNull():
            problems.append(f'tip "{tip_name}" has no shape')
    shape = getattr(obj, 'Shape', None)
    if (
        shape is not None
        and shape.isNull()
        and obj.TypeId not in _GEOMETRY_FREE_TYPES
    ):
        problems.append('no shape')
    # Features nested in a body keep their own state; a failing fillet deep in
    # the tree is exactly what makes a move look successful but be useless.
    for member in _contained_objects(obj)[1:]:
        member_state = {str(item) for item in (getattr(member, 'State', None) or [])}
        bad_member = sorted(member_state & {'Invalid', 'Error'})
        if bad_member:
            problems.append(
                f'{getattr(member, "Label", "?")}: {", ".join(bad_member)}',
            )
    return {'ok': not problems, 'problems': problems, 'state': sorted(state)}


#: Failure markers FreeCAD puts on an object it could not recompute.
_BAD_STATE_MARKERS = frozenset({'Invalid', 'Error'})


def _bad_state(obj: fc.DocumentObject) -> list[str]:
    """Return the failure markers FreeCAD put on ``obj`` (empty when healthy)."""
    state = {str(item) for item in (getattr(obj, 'State', None) or [])}
    return sorted(state & _BAD_STATE_MARKERS)


def _subelement_signature(shape: Any, name: str) -> Optional[tuple[Any, ...]]:
    """Return a geometry fingerprint of sub-element ``name`` of ``shape``.

    ``None`` means the name does not resolve to an element. The fingerprint is
    the element kind plus its bounding box, which is independent of the naming
    scheme FreeCAD uses, so an element can be found again after the names of a
    copied shape changed.
    """
    if shape is None:
        return None
    try:
        element = shape.getElement(name or '')
    except Exception:  # noqa: BLE001 - unknown, out-of-range or stale name.
        return None
    try:
        box = element.BoundBox
        center = box.Center
    except Exception:  # noqa: BLE001 - an element without a bounding box.
        return None
    return (
        type(element).__name__,
        round(center.x, 5),
        round(center.y, 5),
        round(center.z, 5),
        round(box.XLength, 5),
        round(box.YLength, 5),
        round(box.ZLength, 5),
    )


def _subelement_index(shape: Any) -> dict[tuple[Any, ...], list[str]]:
    """Map every geometry fingerprint of ``shape`` to the names carrying it."""
    index: dict[tuple[Any, ...], list[str]] = {}
    for prefix, elements in (
        ('Vertex', getattr(shape, 'Vertexes', []) or []),
        ('Edge', getattr(shape, 'Edges', []) or []),
        ('Face', getattr(shape, 'Faces', []) or []),
    ):
        for number in range(1, len(elements) + 1):
            name = f'{prefix}{number}'
            fingerprint = _subelement_signature(shape, name)
            if fingerprint is not None:
                index.setdefault(fingerprint, []).append(name)
    return index


def _subelement_signatures(
    objects: list[fc.DocumentObject],
) -> dict[tuple[str, str], tuple[Any, ...]]:
    """Record ``(object Name, sub-element name) -> fingerprint`` for ``objects``.

    Taken in the *source* document while the shapes are intact, so the
    fingerprints can be matched against the copies even when FreeCAD renamed
    the sub-elements while writing and re-reading the project file.
    """
    signatures: dict[tuple[str, str], tuple[Any, ...]] = {}
    for obj in objects:
        for _prop, _type_id, referenced, names in _linksub_entries(obj):
            shape = getattr(referenced, 'Shape', None)
            for name in names:
                key = (_obj_name(referenced), name)
                if key in signatures:
                    continue
                fingerprint = _subelement_signature(shape, name)
                if fingerprint is not None:
                    signatures[key] = fingerprint
    return signatures


def _remap_names(
    prop: str,
    referenced: fc.DocumentObject,
    names: list[str],
    signatures: dict[tuple[str, str], tuple[Any, ...]],
) -> tuple[list[str], list[str], list[str]]:
    """Rewrite the sub-element names that no longer resolve on ``referenced``.

    A name that still resolves is kept. A name that does not is replaced by
    the name of the element with the same fingerprint as in the source; when
    nothing matches, it is dropped (a broken reference is worse than none: it
    makes the whole feature fail). Returns ``(names, changes, dropped)``.
    """
    shape = getattr(referenced, 'Shape', None)
    if shape is None:
        return list(names), [], []
    kept = [name for name in names if _subelement_signature(shape, name) is not None]
    unresolved = [name for name in names if name not in kept]
    if not unresolved:
        return kept, [], []
    index = _subelement_index(shape)
    referenced_name = _obj_name(referenced)
    used = set(kept)
    changes: list[str] = []
    dropped: list[str] = []
    for name in unresolved:
        fingerprint = signatures.get((referenced_name, name))
        candidates = [
            candidate for candidate in index.get(fingerprint, [])
            if candidate not in used
        ] if fingerprint is not None else []
        if candidates:
            kept.append(candidates[0])
            used.add(candidates[0])
            changes.append(f'{prop}: {name} -> {candidates[0]}')
        else:
            dropped.append(f'{prop}: {name}')
    return kept, changes, dropped


def _linksub_entries(
    obj: fc.DocumentObject,
) -> list[tuple[str, str, fc.DocumentObject, list[str]]]:
    """Return ``(property, type id, referenced object, sub-element names)``."""
    entries: list[tuple[str, str, fc.DocumentObject, list[str]]] = []
    for prop in list(getattr(obj, 'PropertiesList', []) or []):
        try:
            type_id = obj.getTypeIdOfProperty(prop)
        except Exception:  # noqa: BLE001 - a property without a type id.
            continue
        if type_id not in _LINKSUB_TYPES:
            continue
        try:
            value = getattr(obj, prop)
        except Exception:  # noqa: BLE001 - a reference that cannot be read.
            continue
        if type_id in _LINKSUB_LIST_TYPES:
            for item in list(value or []):
                if not item or item[0] is None:
                    continue
                names = list(item[1]) if len(item) > 1 and item[1] else []
                entries.append((prop, type_id, item[0], names))
        elif value and value[0] is not None:
            names = list(value[1]) if len(value) > 1 and value[1] else []
            entries.append((prop, type_id, value[0], names))
    return entries


def _repair_linksub_references(
    obj: fc.DocumentObject,
    signatures: dict[tuple[str, str], tuple[Any, ...]],
) -> list[dict[str, Any]]:
    """Restore the sub-element references of ``obj`` that broke in the copy.

    Only properties that actually carry sub-element names are touched, and a
    property is written back only when at least one name changed, so an intact
    reference (``Profile``, ``AttachmentSupport``) is left alone.
    """
    repairs: list[dict[str, Any]] = []
    for prop in list(getattr(obj, 'PropertiesList', []) or []):
        try:
            type_id = obj.getTypeIdOfProperty(prop)
        except Exception:  # noqa: BLE001
            continue
        if type_id not in _LINKSUB_TYPES:
            continue
        try:
            value = getattr(obj, prop)
        except Exception:  # noqa: BLE001
            continue
        changes: list[str] = []
        dropped: list[str] = []
        replacement: Any = None
        if type_id in _LINKSUB_LIST_TYPES:
            rebuilt = []
            for item in list(value or []):
                if not item or item[0] is None:
                    rebuilt.append(item)
                    continue
                names = list(item[1]) if len(item) > 1 and item[1] else []
                new_names, item_changes, item_dropped = _remap_names(
                    prop, item[0], names, signatures,
                )
                changes.extend(item_changes)
                dropped.extend(item_dropped)
                rebuilt.append((item[0], new_names))
            if changes or dropped:
                replacement = rebuilt
        elif value and value[0] is not None:
            names = list(value[1]) if len(value) > 1 and value[1] else []
            new_names, changes, dropped = _remap_names(
                prop, value[0], names, signatures,
            )
            if changes or dropped:
                replacement = (value[0], new_names)
        if replacement is None:
            continue
        try:
            setattr(obj, prop, replacement)
        except Exception as exc:  # noqa: BLE001 - reported as data.
            repairs.append({
                'object': _obj_name(obj),
                'label': getattr(obj, 'Label', ''),
                'action': f'could not rewrite {prop}',
                'detail': f'{type(exc).__name__}: {exc}',
                'dropped': dropped,
            })
            continue
        repairs.append({
            'object': _obj_name(obj),
            'label': getattr(obj, 'Label', ''),
            'action': 'restored sub-element references',
            'detail': ', '.join(changes) or 'removed references that no longer resolve',
            'dropped': dropped,
        })
    return repairs


def _body_feature_chain(body: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the features of ``body`` from the base to the ``Tip``."""
    chain: list[fc.DocumentObject] = []
    seen: set[int] = set()
    current = getattr(body, 'Tip', None)
    while current is not None and id(current) not in seen:
        seen.add(id(current))
        chain.append(current)
        nxt = getattr(current, 'BaseFeature', None)
        if nxt is None:
            base = getattr(current, 'Base', None)
            nxt = base[0] if isinstance(base, tuple) else None
        current = nxt
    chain.reverse()
    return chain


def _rebuildable(feature: fc.DocumentObject) -> bool:
    """True when ``feature`` is defined by its own profile, not by a shape.

    A pad or a pocket is driven by its sketch, so it can be attached to any
    earlier feature of the same body and still mean the same thing. A dress-up
    (chamfer, fillet, draft, thickness) is driven by sub-elements of the shape
    it modifies: hand it another shape and the names mean nothing, so it must
    be suppressed instead.
    """
    if 'Profile' not in list(getattr(feature, 'PropertiesList', []) or []):
        return False
    return getattr(feature, 'Profile', None) is not None


def _suppress_broken_cascade(
    body: fc.DocumentObject,
    recompute: Any = None,
) -> list[dict[str, Any]]:
    """Repair the first failing feature of ``body`` without losing the part.

    FreeCAD cannot drop one feature out of a ``PartDesign`` chain: the features
    consuming it would keep pointing at a shape that no longer exists. Only the
    consumers that genuinely need that shape are therefore suppressed, i.e. the
    dress-ups, while every later feature that builds on its own profile is
    re-based onto the last healthy feature instead. The body is finally
    re-tipped on the last healthy feature, so a broken chamfer costs the chamfer
    and the fillets stacked on it, not the pads and holes of the whole part.

    ``recompute`` is called after every change so the effect of each step is
    measured on the real state; a re-base that does not fix the feature is
    undone and the feature is suppressed instead.

    Returns a one-entry list describing what was done (empty when healthy).
    """
    chain = _body_feature_chain(body)
    broken_index: Optional[int] = None
    for index, feature in enumerate(chain):
        if _bad_state(feature):
            broken_index = index
            break
    if broken_index is None:
        return []
    broken = chain[broken_index]
    healthy = chain[broken_index - 1] if broken_index > 0 else None

    def _settle() -> None:
        if recompute is not None:
            recompute()

    suppressed: list[str] = []
    rebased: list[str] = []
    if 'Suppressed' in list(getattr(broken, 'PropertiesList', []) or []):
        try:
            broken.Suppressed = True
            suppressed.append(getattr(broken, 'Label', ''))
        except Exception:  # noqa: BLE001 - judged by the next recompute.
            pass

    for downstream in chain[broken_index + 1:]:
        if 'Suppressed' not in list(
            getattr(downstream, 'PropertiesList', []) or [],
        ):
            continue
        if getattr(downstream, 'Suppressed', False):
            continue
        if healthy is not None and _rebuildable(downstream):
            original = getattr(downstream, 'BaseFeature', None)
            try:
                downstream.BaseFeature = healthy
            except Exception:  # noqa: BLE001 - fall back to suppression.
                pass
            else:
                _settle()
                if not _bad_state(downstream):
                    healthy = downstream
                    rebased.append(getattr(downstream, 'Label', ''))
                    continue
                # The re-base did not help: put the original link back so the
                # suppression below is the only change left on this feature.
                try:
                    downstream.BaseFeature = original
                except Exception:  # noqa: BLE001
                    pass
        try:
            downstream.Suppressed = True
            suppressed.append(getattr(downstream, 'Label', ''))
        except Exception:  # noqa: BLE001 - judged by the next recompute.
            continue

    tip_target = ''
    if healthy is not None:
        try:
            body.Tip = healthy
            tip_target = getattr(healthy, 'Label', '')
        except Exception:  # noqa: BLE001 - the next recompute decides.
            tip_target = ''

    if not suppressed and not rebased and not tip_target:
        # Nothing left to change: the feature is broken for a reason this
        # ladder cannot fix, so stop instead of reporting the same repair
        # again on every pass.
        return []

    parts = [', '.join(_bad_state(broken))]
    parts.append(f'suppressed {", ".join(suppressed) or "nothing"}')
    if rebased:
        parts.append(
            f're-based {", ".join(rebased)} on '
            f'"{getattr(healthy, "Label", "")}"',
        )
    if tip_target:
        parts.append(
            f're-tipped the body "{getattr(body, "Label", "")}" '
            f'on "{tip_target}"',
        )
    detail = '; '.join(part for part in parts if part)
    return [{
        'object': _obj_name(broken),
        'label': getattr(broken, 'Label', ''),
        'action': 'repaired a feature that does not recompute',
        'detail': detail,
        'dropped': [],
        'suppressed': suppressed,
        'rebased': rebased,
    }]


def _recompute_quietly(doc: fc.Document) -> None:
    """Recompute ``doc`` without flooding the console with the fallout."""
    with suppress_console_warnings():
        try:
            doc.recompute()
        except Exception:  # noqa: BLE001 - the caller inspects the states.
            pass


def _repair_copied_objects(
    copies: list[fc.DocumentObject],
    signatures: dict[tuple[str, str], tuple[Any, ...]],
) -> list[dict[str, Any]]:
    """Bring the copies of a merge back to a recomputable state.

    Two repairs are attempted, cheapest first:

    1. a sub-element reference (``Chamfer.Base = (pad, ['Edge4'])``) whose name
       no longer resolves is renamed to the element with the same geometry, so
       the dress-up keeps the faces and edges it was built from;
    2. a feature that still does not recompute is repaired through
       ``_suppress_broken_cascade``: only the dress-ups stacked on it are
       suppressed, every later feature that builds on its own profile is
       re-based onto the last healthy feature and the body is re-tipped there,
       so the part keeps its pads and holes.

    Returns a list of ``{'object', 'label', 'action', 'detail', 'dropped'}``.
    """
    repairs: list[dict[str, Any]] = []
    documents: list[fc.Document] = []
    for copy in copies:
        doc = getattr(copy, 'Document', None)
        if doc is not None and doc not in documents:
            documents.append(doc)
    for copy in copies:
        for member in _contained_objects(copy):
            repairs.extend(_repair_linksub_references(member, signatures))
    if repairs:
        for doc in documents:
            _recompute_quietly(doc)
    for copy in copies:
        bodies = [
            member for member in _contained_objects(copy)
            if member.TypeId == 'PartDesign::Body'
        ]
        for body in bodies:
            if not any(_bad_state(item) for item in _contained_objects(body)):
                continue
            # A chain can hold several failing features; each pass repairs the
            # first one and settles the body, so the loop converges quickly.
            doc = body.Document
            for _attempt in range(16):
                found = _suppress_broken_cascade(
                    body, lambda doc=doc: _recompute_quietly(doc),
                )
                if not found:
                    break
                repairs.extend(found)
                _recompute_quietly(doc)
    return repairs


def _new_object_names(doc: fc.Document, before: set[str]) -> list[str]:
    """Return the names of the objects ``doc`` gained since ``before``.

    Objects that were already removed again (a failed merge leaves deleted
    references behind) are skipped instead of raising on ``obj.Name``.
    """
    names: list[str] = []
    for obj in list(getattr(doc, 'Objects', []) or []):
        try:
            name = obj.Name
        except Exception:  # noqa: BLE001 - deleted object, nothing to report.
            continue
        if name not in before:
            names.append(name)
    return names


def _remove_objects(doc: fc.Document, names: list[str]) -> list[str]:
    """Remove ``names`` from ``doc``, children first; returns what was removed.

    Children are removed before their parents because a ``PartDesign`` body
    refuses to lose a feature it still uses, and removing a parent silently
    invalidates the children that are left behind.

    The owned content of the requested objects is removed with them (see
    ``_deletion_closure``). ``removeObject`` does not cascade, so deleting a
    ``PartDesign::Body`` alone would leave its sketch, pads, dress-ups and
    ``Origin`` behind; those orphans land at the ROOT of the construction tree
    because they lost their last parent. Owned objects that another object still
    depends on are spared.

    The parents of the removed objects are collected BEFORE anything is deleted
    and their tree nodes are refreshed afterwards: a branch whose children
    changed is exactly the branch FreeCAD does not rebuild, so the remaining
    body features would otherwise hang at the ROOT of the construction tree.
    """
    order = {
        _obj_name(obj): index
        for index, obj in enumerate(list(getattr(doc, 'Objects', []) or []))
    }
    parents: list[fc.DocumentObject] = []
    roots: list[fc.DocumentObject] = []
    for name in names:
        obj = doc.getObject(name) if name else None
        if obj is None:
            continue
        roots.append(obj)
        for parent in list(getattr(obj, 'InList', []) or []):
            if parent is not None and not any(parent is known for known in parents):
                parents.append(parent)

    owned, _spared = _deletion_closure(doc, roots)
    to_remove: list[fc.DocumentObject] = []
    for member in owned:
        if not any(member is item for item in to_remove):
            to_remove.append(member)

    removed: list[str] = []
    for member in sorted(
        to_remove,
        key=lambda obj: order.get(_obj_name(obj), -1),
        reverse=True,
    ):
        name = _obj_name(member)
        if not name or doc.getObject(name) is None:
            continue
        try:
            doc.removeObject(name)
            removed.append(name)
        except Exception:  # noqa: BLE001 - a rollback is best effort.
            continue
    _refresh_trees_for([
        parent for parent in parents
        if _obj_name(parent) and doc.getObject(_obj_name(parent)) is not None
    ])
    return removed


def _copy_subtree_into_document(
    objects: list[fc.DocumentObject],
    source: fc.Document,
    target: fc.Document,
    signatures: Optional[dict[tuple[str, str], tuple[Any, ...]]] = None,
) -> list[fc.DocumentObject]:
    """Copy ``objects`` (children and dependencies included) into ``target``.

    ``Document.copyObject`` resolves the dependencies of the copied objects by
    NAME *inside the target document*, so every name the target already holds
    (``Origin``, ``X_Axis``, ``XY_Plane``, ...) silently re-binds a copied
    ``PartDesign::Body`` to the wrong object: ``Origin`` ends up pointing at a
    plain datum, the sketches lose their support and the ``Tip`` is dropped,
    which FreeCAD then reports as
    ``Bad object "...Origin" linked to the Origin of "..."``.

    The objects are therefore transferred the way FreeCAD itself saves and
    reopens a project: the source is written to a temporary copy on disk, that
    copy is pruned to the wanted objects, recomputed and merged into the target
    with ``Document.mergeProject``, which renumbers the names it must and
    rewrites every internal reference to the renamed objects.

    The pruned copy is recomputed *before* it is written, because dropping the
    neighbours leaves the topology maps of the kept features pointing at
    sub-elements that are gone; a file saved mid-prune imports references that
    cannot be resolved ("Edge4" of a face that no longer exists, "No edges
    specified" from a dress-up). Settling the copy first means the merge only
    ever imports references that already resolve in a consistent document.

    ``signatures`` (the geometry fingerprints taken in the source) is accepted
    so the caller's repair phase can keep using one call signature; staging
    itself does not need it.

    Nothing is ever left half-transferred: when the merge or the name mapping
    fails, the objects the merge already added are removed again and the error
    is re-raised, so the target is unchanged and the source keeps its part.

    Returns the copies of ``objects``, in the same order.
    """
    if not objects:
        return []
    keep = {obj.Name for obj in _dependency_closure(objects)}
    staged_names: list[str] = []
    staged_types: list[str] = []

    temp_dir = tempfile.mkdtemp(prefix='rc_mcp_move_')
    try:
        project = os.path.join(temp_dir, 'part.FCStd')
        source.saveCopy(project)
        staging = fc.openDocument(project)
        if staging is None:
            raise RuntimeError(f'FreeCAD could not reopen the copy of "{source.Name}".')
        try:
            for name in [obj.Name for obj in staging.Objects]:
                if name in keep:
                    continue
                if staging.getObject(name) is not None:
                    staging.removeObject(name)
            # Settle the pruned copy: this rewrites the topology maps of the
            # kept features while the document is still self-consistent, so the
            # sub-element references written to disk are the ones that resolve.
            _recompute_quietly(staging)
            if signatures:
                # Pruning renumbered the sub-elements of the kept features, so
                # a reference saved against the old mapping ("Edge4") may name
                # nothing in the pruned copy. Restoring it from its geometry
                # here keeps the imported part intact instead of shipping a
                # broken dress-up that the target could only suppress.
                repaired = False
                for staged in list(staging.Objects):
                    if _repair_linksub_references(staged, signatures):
                        repaired = True
                if repaired:
                    _recompute_quietly(staging)
            staged_names = [obj.Name for obj in staging.Objects]
            staged_types = [obj.TypeId for obj in staging.Objects]
            with suppress_console_warnings():
                staging.save()
        finally:
            fc.closeDocument(staging.Name)

        _activate_document(target)
        before = {obj.Name for obj in target.Objects}
        added: list[str] = []
        try:
            # The target's element-map parser prints "Missing element name
            # prefix id" for every subelement it can no longer address: those
            # belong to the neighbours pruned out of the staged copy, not to
            # the imported geometry, so the noise is muted. Real failures are
            # still reported by ``_object_health``.
            with suppress_console_warnings():
                target.mergeProject(project)
                added = _new_object_names(target, before)
                try:
                    target.recompute()
                except Exception:  # noqa: BLE001 - judged by the caller.
                    pass
        except Exception:
            _remove_objects(target, _new_object_names(target, before))
            raise

        try:
            mapping = _map_copied_objects(
                staged_names, staged_types, added, target,
            )
        except Exception:
            _remove_objects(target, added)
            raise
        copies = [mapping[obj.Name] for obj in objects]
        # ``mergeProject`` builds the view providers of the imported objects
        # from scratch and can leave a body with a HIDDEN ``Tip``: the body then
        # draws nothing in the 3D view and in every snapshot although every
        # data-level tool reports it as present. Restoring the tip and
        # rebuilding the tree nodes belongs to the transfer itself.
        _restore_imported_view_state(copies)
        return copies
    finally:
        shutil.rmtree(temp_dir, ignore_errors=True)


def move_objects_to_document(
    object_labels: list[str],
    document: str,
    source_document: str = '',
) -> dict[str, Any]:
    """Move objects (with the children of containers) into another document.

    GenCAD can leave a generated part in its own temporary document: move it into
    the project document here, then close the emptied temporary document with
    ``close_document(name, discard_changes=True)``.

    Objects are resolved by ``Label`` first, then ``Name``, in
    ``source_document`` (active by default) and copied into ``document`` with
    everything nested inside them. The originals are removed only after the copy
    succeeded, so a failed copy never loses the part. Placements are carried over
    unchanged.

    A ``PartDesign`` feature (a pad, a sketch) is meaningless on its own, so
    naming one moves the whole ``PartDesign::Body`` that owns it; ``requested``
    reports what was asked for. Move containers (``App::Part``) or bodies, never
    single features.

    A broken part is moved too and the copy is repaired instead of rejected:
    renumbered sub-element references are restored from geometry, a still-failing
    feature is suppressed, later profile-based features are re-based onto the last
    healthy one. Only the failing feature's detail is lost. Repairs are reported
    per object in ``repaired`` and in the top-level ``repairs``.

    The transfer never leaves the part INVISIBLE: ``mergeProject`` rebuilds the
    view providers and can hand over a ``PartDesign::Body`` whose ``Tip`` (the
    last feature of its build chain) is hidden, which makes the body draw nothing
    in the 3D view even though every tool reports it as present. Every hidden tip
    is made visible again (``tips_made_visible``) and the construction-tree nodes
    of the copies are rebuilt, so the transferred features stay under their body
    instead of falling to the ROOT of the tree. A deliberately hidden object is
    not shown — only the tip of a body is restored.

    A copy that survives none of the repairs is NOT a move: only that object is
    removed again (its siblings stay), the source keeps it, ``success`` is false
    and the reason is in ``errors``. A merge that fails halfway is rolled back the
    same way.

    Args:
        object_labels: Labels (preferred) or Names of the objects to move.
        document: Target document (Name or Label), e.g. the project document.
        source_document: Document holding the objects (active one by default).

    Returns:
        ``moved`` (per object: Name/Label/Type in the target, children Labels,
        ``requested``, ``source_label``, ``health``, ``repaired``),
        ``removed_from_source``, ``not_found``, ``errors``, ``warnings``,
        ``repairs``, ``tips_made_visible`` and ``source_objects_left``.
    """
    wanted = [str(item).strip() for item in (object_labels or []) if str(item).strip()]
    if not wanted:
        raise RuntimeError(
            'The "object_labels" argument must contain at least one object.',
        )
    target_name = (document or '').strip()
    if not target_name:
        raise RuntimeError('The "document" argument must name the target document.')

    def _impl() -> dict[str, Any]:
        target = _resolve_document(target_name)
        source = _resolve_document(source_document)
        if source is target:
            raise RuntimeError(
                f'Source and target documents are the same ("{target.Name}").',
            )
        not_found: list[str] = []
        errors: list[dict[str, str]] = []
        warnings: list[str] = []
        roots: list[tuple[str, fc.DocumentObject]] = []
        carried_over: set[str] = set()

        for item in wanted:
            try:
                obj = _resolve_object_in(source, item)
            except RuntimeError:
                not_found.append(item)
                continue
            obj = _promote_to_body(obj)
            if obj.Name in carried_over:
                # Already carried over inside another moved container.
                continue
            for member in _contained_objects(obj):
                carried_over.add(member.Name)
            roots.append((item, obj))

        # Fingerprints of the sub-elements every feature references, taken while
        # the source shapes are still intact: the merge may rename them.
        signatures = _subelement_signatures(
            [member for _item, obj in roots for member in _contained_objects(obj)],
        )

        # Everything travels in ONE project merge: saves the source once and
        # lets FreeCAD resolve the names of the whole batch at the same time.
        copies: list[fc.DocumentObject] = []
        if roots:
            with _transaction(target, 'MCP: move objects in'):
                try:
                    copies = _copy_subtree_into_document(
                        [obj for _item, obj in roots], source, target,
                        signatures,
                    )
                except Exception as exc:  # noqa: BLE001 - reported as data.
                    errors.append({
                        'object': ', '.join(item for item, _obj in roots),
                        'error': f'{type(exc).__name__}: {exc}',
                    })

        # A copy FreeCAD cannot recompute is repaired before it is judged: a
        # renamed sub-element reference is restored from its geometry and a
        # feature that still fails is suppressed with its consumers, so the
        # rest of the part stays usable instead of being thrown away.
        repairs: list[dict[str, Any]] = []
        tips_restored: list[str] = []
        if copies:
            with _transaction(target, 'MCP: repair the copied objects'):
                try:
                    repairs = _repair_copied_objects(copies, signatures)
                except Exception as exc:  # noqa: BLE001 - reported as data.
                    warnings.append(
                        f'automatic repair of the copy failed: '
                        f'{type(exc).__name__}: {exc}',
                    )
            # A repair can suppress a failing feature and re-base the chain onto
            # the last healthy one, which installs a NEW tip; restoring it again
            # here makes sure the state the caller inspects is the visible one.
            tips_restored = _restore_imported_view_state(copies)
        # ``repairs`` carries the full ladder detail; ``repaired`` is just the
        # names of the objects it touched, which is what a caller checks first.
        repaired = [entry['object'] for entry in repairs if entry.get('object')]

        moved: list[dict[str, Any]] = []
        broken: list[dict[str, Any]] = []
        for (item, obj), copy in zip(roots, copies):
            info = _obj_basic_info(copy)
            info['requested'] = item
            info['source_label'] = getattr(obj, 'Label', '')
            info['children'] = [
                getattr(child, 'Label', '')
                for child in _contained_objects(copy)[1:]
            ]
            copy_repairs = [
                entry for entry in repairs
                if entry['object'] in {
                    _obj_name(member) for member in _contained_objects(copy)
                }
            ]
            if copy_repairs:
                info['repaired'] = copy_repairs
            health = _object_health(copy)
            if health is not None:
                info['health'] = health
                if not health['ok']:
                    broken.append({
                        'object': _obj_name(copy),
                        'problems': health['problems'],
                    })
            moved.append(info)

        # A copy that still does not recompute is useless to every downstream
        # tool (links, collisions, meshing). Remove only THAT root and keep its
        # siblings: one bad object must not undo the whole batch.
        if broken:
            broken_names = {entry['object'] for entry in broken}
            kept: list[dict[str, Any]] = []
            kept_copies: list[fc.DocumentObject] = []
            for info, copy in zip(moved, copies):
                if _obj_name(copy) not in broken_names:
                    kept.append(info)
                    kept_copies.append(copy)
                    continue
                names_to_undo = [
                    _obj_name(member) for member in _contained_objects(copy)
                ]
                with _transaction(target, 'MCP: roll back a broken copy'):
                    undone = _remove_objects(target, names_to_undo)
                warnings.extend(
                    f'{name} was removed from "{target.Name}" again after the '
                    'failed move'
                    for name in undone
                )
            for entry in broken:
                errors.append({
                    'object': entry['object'],
                    'error': (
                        'the copy does not recompute in the target '
                        f'({"; ".join(entry["problems"])}); it was removed '
                        'again and the source is unchanged'
                    ),
                })
            moved = kept
            copies = kept_copies
            if not copies:
                return {
                    'success': False,
                    'target': target.Name,
                    'source': source.Name,
                    'moved': [],
                    'removed_from_source': [],
                    'not_found': not_found,
                    'repaired': repaired,
                    'errors': errors,
                    'warnings': warnings,
                    'repairs': repairs,
                    'tips_made_visible': tips_restored,
                    'source_objects_left': len(
                        list(getattr(source, 'Objects', []) or []),
                    ),
                }

        removed: list[str] = []
        # Only remove what the target really received; a failed merge leaves the
        # source untouched, so the part is never lost. The names are collected
        # BEFORE anything is removed: ``_remove_objects`` deletes the owned
        # content too (features, Origin, children), so every later read of a
        # member would raise ``ReferenceError`` on a deleted object.
        to_remove: list[str] = []
        for (_item, obj), copy in zip(roots, copies):
            if copy is None:
                continue
            for member in _contained_objects(obj):
                name = _obj_name(member)
                if name and name not in to_remove:
                    to_remove.append(name)
        if to_remove:
            with _transaction(source, 'MCP: remove moved objects'):
                removed.extend(_remove_objects(source, to_remove))

        return {
            'success': bool(moved) and not errors,
            'target': target.Name,
            'source': source.Name,
            'moved': moved,
            'removed_from_source': removed,
            'not_found': not_found,
            'repaired': repaired,
            'repairs': repairs,
            'tips_made_visible': tips_restored,
            'errors': errors,
            'warnings': warnings,
            'source_objects_left': len(list(getattr(source, 'Objects', []) or [])),
        }

    return run_on_main_thread(_impl)


def create_robot(name: str = 'Robot') -> dict[str, Any]:
    """Create a new empty Cross::Robot container."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        with _transaction(doc, 'MCP: create robot'):
            robot = make_robot(name, doc)
        return _obj_basic_info(robot)

    return run_on_main_thread(_impl)


def create_link(robot: str, name: str = 'Link', add_to_robot: bool = True) -> dict[str, Any]:
    """Create a new Cross::Link and optionally add it to a robot."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robot_obj = _resolve_robot(robot)
        with _transaction(doc, 'MCP: create link'):
            link = make_link(name, doc, recompute_after=False)
            if add_to_robot:
                link.adjustRelativeLinks(robot_obj)
                robot_obj.addObject(link)
        return _obj_basic_info(link)

    return run_on_main_thread(_impl)


def create_links_filled(robot: str, object_labels: list[str]) -> dict[str, Any]:
    """Create Cross::Link objects filled with Real/Visual from existing objects.

    ``object_labels`` lists the Labels of the source objects (Name accepted as
    fallback).
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robot_obj = _resolve_robot(robot)
        objs = [_resolve_object(n) for n in object_labels]
        with _transaction(doc, 'MCP: create filled links'):
            links = make_robot_links_filled(objs, robot=robot_obj)
        if not links:
            raise RuntimeError('No links were created. Check that objects are valid parts/bodies.')
        return {'links': [_obj_basic_info(l) for l in links]}

    return run_on_main_thread(_impl)


def create_joint(
    robot: str,
    name: str = 'Joint',
    parent_link: str = '',
    child_link: str = '',
    type: str = 'fixed',
    lower: float = 0.0,
    upper: float = 0.0,
    effort: float = 0.0,
    velocity: float = 0.0,
) -> dict[str, Any]:
    """Create a Cross::Joint between two links and set its properties.

    ``name`` is used ONLY when creating a joint WITHOUT links (both
    ``parent_link`` and ``child_link`` empty). With both links given the joint is
    created between them and named automatically — ``name`` is ignored.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robot_obj = _resolve_robot(robot)
        with _transaction(doc, 'MCP: create joint'):
            if parent_link and child_link:
                parent = _resolve_link(parent_link)
                child = _resolve_link(child_link)
                joint = make_robot_joint_filled(parent, child, robot=robot_obj)
                if not joint:
                    raise RuntimeError('Failed to create joint between the given links.')
            else:
                joint = make_joint(name, doc, robot=robot_obj, recompute_after=False)
            if type:
                joint.Type = type
            joint.LowerLimit = lower
            joint.UpperLimit = upper
            joint.Effort = effort
            joint.Velocity = velocity
        return _obj_basic_info(joint)

    return run_on_main_thread(_impl)


def create_joints_filled(
    robot: str,
    link_labels_in_order: list[str],
    connect_type: str = 'chain',
) -> dict[str, Any]:
    """Create joints between links: ``chain`` = consecutive links,
    ``spider`` = all to the first (hub) link.

    ``link_labels_in_order`` lists link Labels in connection order (Name
    accepted as fallback).
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robot_obj = _resolve_robot(robot)
        links = [_resolve_link(n) for n in link_labels_in_order]
        if len(links) < 2:
            raise RuntimeError('At least 2 links are required.')
        with _transaction(doc, 'MCP: create filled joints'):
            joints = make_robot_joints_filled(
                links,
                robot=robot_obj,
                joints_group_connect_type=connect_type,
            )
        if not joints:
            raise RuntimeError('No joints were created.')
        return {'joints': [_obj_basic_info(j) for j in joints]}

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Collision tool
# ---------------------------------------------------------------------------

#: Collision type -> (bound-creation function, human-readable label).
_COLLISION_TYPES: dict[str, tuple[Any, str]] = {
    'copy': (createCollisionCopyObj, 'collision copy'),
    'box': (createBoundBox, 'collision box'),
    'sphere': (createBoundSphere, 'collision sphere'),
    'cylinder_z': (createBoundZAlignedCylinder, 'collision cylinder z'),
    'cylinder_x': (createBoundXAlignedCylinder, 'collision cylinder x'),
    'cylinder_y': (createBoundYAlignedCylinder, 'collision cylinder y'),
}


def _validate_collision_type(type: str) -> tuple[Any, str]:
    """Return ``(bound_func, label)`` for a collision type or raise."""
    if type not in _COLLISION_TYPES:
        valid = ', '.join(f"'{t}'" for t in sorted(_COLLISION_TYPES))
        raise ValueError(f'Unknown collision type {type!r}. Valid types: {valid}.')
    return _COLLISION_TYPES[type]


def create_collision(link_or_robot: str, type: str = 'copy') -> dict[str, Any]:
    """Create a collision for a single link or robot (default ``copy``).

    Not exposed as an MCP tool: called internally by ``create_collisions``.
    """
    bound_func, label = _validate_collision_type(type)

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        obj = _resolve_object(link_or_robot)
        # createBoundObjects reads the current selection; select the object.
        fcgui.Selection.clearSelection()
        fcgui.Selection.addSelection(doc.Name, obj.Name)
        with _transaction(doc, f'MCP: {label}'):
            createBoundObjects(createBoundFunc=bound_func)
        fcgui.Selection.clearSelection()
        return {'status': 'ok', 'created_for': obj.Name, 'method': label, 'type': type}

    return run_on_main_thread(_impl)


def create_collisions(
    link_or_robot: list[str],
    type: list[str] | str = 'copy',
) -> dict[str, Any]:
    """Create collisions for several links/robots in ONE call.

    ``link_or_robot`` is a list of names/Labels; ``type`` is one type for all or
    a list parallel to it. Default ``copy`` (exact geometry). Primitives
    (``box``, ``sphere``, ``cylinder_z/x/y``) ONLY on explicit user request.

    A robot covers all its links; its own links passed in the same call are
    dropped first, so nothing is collision-ised twice.
    """
    # Normalise `type` into a per-element list.
    if isinstance(type, str):
        types = [type]
    else:
        types = list(type)
    if not types:
        types = ['copy']
    for t in set(types):
        _validate_collision_type(t)

    elements = list(link_or_robot)
    if not elements:
        raise ValueError('link_or_robot must contain at least one link or robot name.')

    def _type_for(index: int) -> str:
        # A single type applies to every element; otherwise it is positional.
        return types[0] if len(types) == 1 else types[index]

    def _impl() -> dict[str, Any]:
        # Resolve everything up front (an unknown name aborts the whole call).
        resolved: list[tuple[str, fc.DocumentObject]] = []
        for name in elements:
            resolved.append((name, _resolve_object(name)))

        # Robot-link de-duplication: a robot covers all its links. Any
        # explicitly-passed link that belongs to a passed robot is removed from
        # the list, so it gets exactly one collision (via the robot).
        robot_links: set[str] = set()
        for _, obj in resolved:
            if is_robot(obj):
                for link in obj.Proxy.get_links():
                    robot_links.add(link.Name)

        created: list[dict[str, Any]] = []
        skipped: list[str] = []
        for index, (name, obj) in enumerate(resolved):
            coll_type = _type_for(index)
            if is_robot(obj):
                kind = 'robot'
            elif is_link(obj):
                kind = 'link'
            else:
                raise RuntimeError(
                    f'"{name}" is not a Cross::Link or Cross::Robot.',
                )
            # Covered by a robot passed in the same call -> avoid duplication.
            if kind == 'link' and obj.Name in robot_links:
                skipped.append(obj.Name)
                continue
            # Delegate the actual work to the single-object create_collision
            # (it re-enters on the main thread, so this is a direct call).
            single = create_collision(name, coll_type)
            created.append({
                'name': name,
                'object': single.get('created_for', obj.Name),
                'kind': kind,
                'type': coll_type,
                'method': single.get('method'),
            })

        result: dict[str, Any] = {
            'status': 'ok',
            'count': len(created),
            'created': created,
        }
        if skipped:
            result['skipped'] = skipped
        return result

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Placement / rotation tools
# ---------------------------------------------------------------------------


def set_object_placement(
    object_name: str,
    x: float = 0.0,
    y: float = 0.0,
    z: float = 0.0,
    rx: float = 0.0,
    ry: float = 0.0,
    rz: float = 0.0,
    euler_units: str = 'deg',
    relative_to: str = 'global',
) -> dict[str, Any]:
    """Set Placement (joint, link, LCS, part) — DISABLED by default.

    Not registered in ``TOOLS``: ``set_placement_between`` is the default
    positioning method. Re-enable only on explicit user request.

    Position the JOINT, not the link (the link follows its joint): 1) position
    the joint (sets ``Origin``); 2) snapshot with ``get_snapshot``; 3) if the
    link stands wrong, fix its contact point with the joint via
    ``relative_to='current'`` (shifts/rotates the link ``MountedPlacement``).
    ``relative_to='global'`` = absolute, ``'current'`` = offset.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        obj = _resolve_object(object_name)
        if euler_units == 'deg':
            rx_r, ry_r, rz_r = math.radians(rx), math.radians(ry), math.radians(rz)
        else:
            rx_r, ry_r, rz_r = rx, ry, rz
        new_placement = fc.Placement(
            fc.Vector(x, y, z),
            fc.Rotation(rx_r, ry_r, rz_r),
        )
        with _transaction(doc, 'MCP: set placement'):
            if is_link(obj) and hasattr(obj, 'MountedPlacement'):
                # For Cross::Link the position relative to the parent joint is
                # stored in MountedPlacement; Placement is managed by the robot.
                if relative_to == 'current':
                    obj.MountedPlacement = obj.MountedPlacement * new_placement
                else:
                    obj.MountedPlacement = new_placement
            elif hasattr(obj, 'Placement'):
                if relative_to == 'current':
                    obj.Placement = obj.Placement * new_placement
                else:
                    obj.Placement = new_placement
            else:
                raise RuntimeError(f'Object "{object_name}" has no Placement property.')
        return _obj_basic_info(obj)

    return run_on_main_thread(_impl)


def _find_link_real_element(link_obj: fc.DocumentObject) -> fc.DocumentObject:
    """Return the FreeCAD link (App::Link) to the Real element of a robot link."""
    for o in getattr(link_obj, 'Group', []):
        if o.Name.startswith('real_') and hasattr(o, 'LinkedObject'):
            return o
    raise RuntimeError(
        f'No Real element found for link "{link_obj.Name}". '
        'Make sure the link has Real geometry and is visible.',
    )


def _reference_paths(link_obj: fc.DocumentObject) -> dict[str, Any]:
    """Return the exact subelement-reference paths for a robot link.

    A positioning reference for ``set_placement_between`` must be
    ``<real_link>.<inner_link_name>.<feature>.<subelement>`` where
    ``<inner_link_name>`` is the **Name of the App::Link inside the Real
    element** — NOT the source body name and NOT the robot link name.

    Several links filled from the **same** source body share one wrapper
    ``App::Part`` and therefore one inner link name. For four wheels created
    from one ``wheel`` body, every wheel link's inner link is ``wheel001``;
    the per-link suffix (``wheel002``, ``wheel003``, ...) is NOT a valid inner
    link name. This helper resolves the real path from the object tree so the
    agent never has to guess it.

    Return a dict with:
    - ``real_link``: Name of the Real element link (``real_l_...``).
    - ``inner_link``: Name of the App::Link inside the Real element.
    - ``feature``: Name of the geometry feature (``Box``, ``Cylinder``, ...)
      when it can be determined, else ``None``.
    - ``prefix``: ready-to-use path prefix
      ``<real_link>.<inner_link>.<feature>`` (feature omitted when unknown).
    - ``example``: a concrete example reference (``<prefix>.Face1``).

    Return an empty dict when the link has no Real element.
    """
    try:
        real_link = _find_link_real_element(link_obj)
    except RuntimeError:
        return {}
    wrapper = _real_link_wrapper(real_link)
    if wrapper is None:
        return {}
    # The inner App::Link is the single App::Link child of the wrapper.
    inner_link = None
    for child in getattr(wrapper, 'Group', []):
        if is_freecad_link(child):
            inner_link = child
            break
    if inner_link is None:
        # Fall back to the wrapper itself (e.g. a plain App::Part).
        inner_link = wrapper
    # The geometry feature is the tip of the PartDesign Body the inner link
    # points to, or the linked object itself.
    linked = getattr(inner_link, 'LinkedObject', None)
    if isinstance(linked, (list, tuple)):
        linked = linked[0] if linked else None
    feature = None
    if linked is not None:
        tip = getattr(linked, 'Tip', None)
        if tip is not None:
            feature = tip.Name
        elif hasattr(linked, 'Shape'):
            feature = linked.Name
    parts = [real_link.Name, inner_link.Name]
    if feature:
        parts.append(feature)
    prefix = '.'.join(parts)
    return {
        'real_link': real_link.Name,
        'inner_link': inner_link.Name,
        'feature': feature,
        'prefix': prefix,
        'example': f'{prefix}.Face1',
    }


def _geometry_token(part: str) -> bool:
    """Return True if ``part`` is a subelement token (``Face1``, ``Edge2``...)."""
    for prefix in ('Face', 'Edge', 'Vertex'):
        if part.startswith(prefix) and part[len(prefix):].isdigit():
            return True
    return False


def _canonical_object_name(doc: fc.Document, name: str) -> str:
    """Return the internal ``Name`` of an object given by ``Name`` or ``Label``."""
    obj = doc.getObject(name)
    if obj is not None:
        return obj.Name
    matches = doc.getObjectsByLabel(name)
    if len(matches) == 1:
        return matches[0].Name
    return name


def _real_link_wrapper(real_link: fc.DocumentObject) -> Optional[fc.DocumentObject]:
    """Return the object the Real ``App::Link`` points to (or None)."""
    linked = getattr(real_link, 'LinkedObject', None)
    if isinstance(linked, (list, tuple)):
        linked = linked[0] if linked else None
    return linked


def _real_tree_names(real_link: fc.DocumentObject) -> set[str]:
    """Return the Names of the objects that belong to a Real element tree."""
    names = {real_link.Name}
    wrapper = _real_link_wrapper(real_link)
    if wrapper is not None:
        names.add(wrapper.Name)
        for item in list(getattr(wrapper, 'OutListRecursive', []) or []):
            names.add(item.Name)
    return names


def _support_object_of_path(
    doc: fc.Document, path: str,
) -> Optional[fc.DocumentObject]:
    """Return the object FreeCAD will use as the attach support of ``path``.

    This reproduces what the workbench does with a selection
    (``parse_freecad_path`` followed by a name scan): the trailing
    ``Face``/``Edge``/``Vertex`` token is dropped and the **deepest remaining
    segment that resolves to a document object** becomes the support object.
    That is why a path naming a container (``MobileRobotChassis.Face53``)
    silently produces a support *on the container*, which has no
    ``Face53`` and later fails inside ``AttachEngine3D``.
    """
    parts = [p for p in path.split('.') if p]
    for name in reversed(parts[:-1]):
        obj = doc.getObject(name)
        if obj is not None:
            return obj
    return None


def _verify_subelement_path(
    doc: fc.Document,
    real_link: fc.DocumentObject,
    path: str,
) -> tuple[Optional[fc.DocumentObject], str, str]:
    """Check that ``path`` really names a face, edge or vertex.

    ``Selection.addSelection`` echoes back whatever string it is given, so a
    selection is no proof at all: FreeCAD resolves the path only later, inside
    ``make_lcs_at_link_body``, where an unresolvable support leaves the created
    LCS ``Invalid`` and the positioning tools die with
    ``AttachEngine3D: subshape not found``.

    The verification mirrors that resolution and then exercises it: the support
    object is looked up like FreeCAD does, the object must belong to the Real
    element tree of ``real_link``, and the sub-shape must resolve to a real
    ``Face``/``Edge``/``Vertex`` of it.

    Return ``(owner, '', shape_type)`` on success and
    ``(None, reason, '')`` when the path cannot work.
    """
    parts = [p for p in path.split('.') if p]
    if len(parts) < 2:
        return None, 'it names an object but no subelement', ''
    token = parts[-1]
    if not _subelement_kind(token):
        return (
            None,
            f'"{token}" is not a subelement token: the path must end with a '
            'Face, Edge or Vertex name',
            '',
        )
    owner = _support_object_of_path(doc, path)
    if owner is None:
        return None, 'no object of the path exists in the document', ''
    if owner.Name not in _real_tree_names(real_link):
        return (
            None,
            f'"{owner.Name}" is not part of the Real element of '
            f'"{real_link.Name}"',
            '',
        )
    try:
        shape = owner.getSubObject(token)
    except Exception as error:  # noqa: BLE001
        return None, f'"{owner.Name}.{token}" cannot be resolved ({error})', ''
    if shape is None:
        return (
            None,
            f'"{owner.Name}" ({owner.TypeId}) has no subelement {token} - a '
            'container has no faces, the path must reach the shape object',
            '',
        )
    # A missing subelement is returned as an EMPTY shape, not as None, and
    # reading `ShapeType` on it raises "cannot determine type of null shape".
    # The null test must therefore come first.
    try:
        is_null = shape.isNull()
    except Exception:  # noqa: BLE001
        is_null = True
    if is_null:
        container_like = (
            owner.isDerivedFrom('App::Part')
            or is_freecad_link(owner)
            or owner.isDerivedFrom('PartDesign::Body')
        )
        if container_like:
            return (
                None,
                f'"{owner.Name}" ({owner.TypeId}) is a container: it groups the '
                'geometry but owns no faces, edges or vertices, so '
                f'"{token}" cannot be resolved on it - the path must reach the '
                'shape object',
                '',
            )
        return (
            None,
            f'"{owner.Name}" ({owner.TypeId}) has no {token}: this object has '
            'no such subelement',
            '',
        )
    try:
        shape_type = str(shape.ShapeType)
    except Exception as error:  # noqa: BLE001
        return None, f'"{owner.Name}.{token}" has no readable shape type ({error})', ''
    if shape_type not in ('Face', 'Edge', 'Vertex'):
        return (
            None,
            f'"{owner.Name}" has no {token} (it resolved to "{shape_type}")',
            '',
        )
    return owner, '', shape_type


def _subelement_path_summary(
    doc: fc.Document, real_link: fc.DocumentObject, limit: int = 4,
) -> str:
    """Return a short description of the valid subelement paths of a Real element.

    Names the leaf objects that actually own geometry plus the shape counts, so
    the caller sees which object to target instead of guessing a container.
    """
    names = _real_tree_names(real_link)
    described: list[str] = []
    # Containers and datum geometry are skipped: they group or annotate the
    # shapes, they do not own the faces a reference must target.
    skipped_types = (
        'App::Part',
        'App::Link',
        'App::Line',
        'App::Point',
        'App::Plane',
        'App::Origin',
    )
    for obj in doc.Objects:
        if obj.Name not in names or not hasattr(obj, 'Shape'):
            continue
        if obj.isDerivedFrom('PartDesign::Body'):
            continue  # The body only mirrors its tip; name the tip instead.
        if any(obj.isDerivedFrom(type_id) for type_id in skipped_types):
            continue
        try:
            shape = obj.Shape
        except Exception:  # noqa: BLE001
            continue
        try:
            if shape is None or shape.isNull():
                continue
        except Exception:  # noqa: BLE001
            continue
        counts = []
        for label, items in (
            ('faces', getattr(shape, 'Faces', [])),
            ('edges', getattr(shape, 'Edges', [])),
            ('vertices', getattr(shape, 'Vertexes', [])),
        ):
            if items:
                counts.append(f'{len(items)} {label}')
        if not counts:
            continue
        described.append(f'{obj.Name} ({", ".join(counts)})')
        if len(described) >= limit:
            break
    if not described:
        return 'the Real element exposes no geometry-bearing object'
    return 'valid leaf objects: ' + '; '.join(described)


def _find_link_by_real_tree(
    doc: fc.Document, name: str,
) -> tuple[Optional[fc.DocumentObject], Optional[fc.DocumentObject]]:
    """Find ``(link, real_link)`` whose Real element tree contains ``name``."""
    obj = doc.getObject(name)
    if obj is None:
        matches = doc.getObjectsByLabel(name)
        if len(matches) == 1:
            obj = matches[0]
    if obj is None:
        return None, None
    for link_obj in doc.Objects:
        if not is_link(link_obj):
            continue
        try:
            real_link = _find_link_real_element(link_obj)
        except RuntimeError:
            continue
        wrapper = _real_link_wrapper(real_link)
        if wrapper is None:
            continue
        out_recursive = list(getattr(wrapper, 'OutListRecursive', []))
        if obj is real_link or obj is wrapper or obj in out_recursive:
            return link_obj, real_link
    return None, None


def _try_select_subelement(
    doc: fc.Document, real_link_name: str, sub_path: str,
) -> bool:
    """Select ``sub_path`` on ``real_link_name`` for the pending tool call.

    The return value is only "the selection call did not raise": FreeCAD
    echoes back whatever string is passed to ``Selection.addSelection``, so a
    non-empty ``SubElementNames`` is NOT proof that the path resolved. It is
    resolved later, by ``make_lcs_at_link_body``, which is why the callers must
    validate the path beforehand with ``_verify_subelement_path``.
    """
    try:
        fcgui.Selection.removeSelection(doc.Name, real_link_name)
    except Exception:  # noqa: BLE001
        pass
    try:
        fcgui.Selection.addSelection(doc.Name, real_link_name, sub_path)
    except Exception:  # noqa: BLE001
        return False
    sel = fcgui.Selection.getSelectionEx(doc.Name, 0)
    for entry in sel:
        if entry.ObjectName == real_link_name and entry.SubElementNames:
            return True
    return False


def _subelement_path_candidates(
    doc: fc.Document,
    real_link: fc.DocumentObject,
    sub: str,
    link_obj: Optional[fc.DocumentObject] = None,
) -> list[str]:
    """Build candidate subelement paths relative to ``real_link``.

    ``sub`` is a user-provided path like ``real_l_chassis001_.chassis001.Box.
    Face3``. The candidates tolerate ``Name``/``Label`` mixups, a redundant or
    omitted wrapper (``App::Part``) level, a missing PartDesign Body level, a
    missing feature level and a redundant Real link prefix. Every candidate is
    verified by the caller, so extra candidates are harmless. A robot link
    (``l_...``) prefix is NOT tolerated: references must start with the Real
    element link (``real_l_...``).
    """
    parts = [p for p in sub.split('.') if p]
    # Tolerate a redundant internal Real link prefix (real_l_...).
    if parts and parts[0].startswith('real_'):
        parts = parts[1:]
    if not parts:
        return []
    candidates: list[str] = []

    def _add(candidate: list[str]) -> None:
        text = '.'.join(candidate)
        if text and text not in candidates:
            candidates.append(text)

    _add(parts)
    mapped = [_canonical_object_name(doc, p) for p in parts]
    _add(mapped)
    wrapper = _real_link_wrapper(real_link)
    if wrapper is None:
        return candidates
    wrapper_name = wrapper.Name
    # The inner App::Link name (the only valid <inner_link_name>). Several
    # links filled from the same source body share one wrapper and therefore
    # one inner link name; the per-link suffix is NOT valid.
    inner_name = None
    for child in getattr(wrapper, 'Group', []):
        if is_freecad_link(child):
            inner_name = child.Name
            break
    if inner_name is None:
        inner_name = wrapper_name
    # If the caller gave a wrong inner-link segment (e.g. "wheel003" instead
    # of "wheel001"), substitute the real one so the reference still resolves.
    if inner_name and mapped and mapped[0] not in (wrapper_name, inner_name):
        _add([inner_name, *mapped[1:]])
        _add([wrapper_name, inner_name, *mapped[1:]])
    rest = mapped[1:] if mapped[0] == wrapper_name else mapped
    # As given under the wrapper, and without the wrapper level.
    _add([wrapper_name, *rest])
    _add(rest)
    bodies = [
        o for o in getattr(wrapper, 'Group', [])
        if o.isDerivedFrom('PartDesign::Body')
    ]
    for body in bodies:
        children = {o.Name for o in getattr(body, 'Group', [])}
        tip = getattr(body, 'Tip', None)
        # Insert the missing Body level: '<wrapper>.<body>.<feature>...'.
        if rest and rest[0] in children:
            _add([wrapper_name, body.Name, *rest])
        # The GUI path goes through the body tip feature: map a non-tip
        # feature (or a missing feature level) to the tip.
        if tip is not None and rest and rest[0] != tip.Name and rest[0] in children:
            _add([wrapper_name, body.Name, tip.Name, *rest[1:]])
            _add([wrapper_name, tip.Name, *rest[1:]])
        if tip is not None and len(rest) == 1 and _geometry_token(rest[0]):
            _add([wrapper_name, body.Name, tip.Name, rest[0]])
            _add([wrapper_name, tip.Name, rest[0]])
    # No candidate drops the container level on purpose: a reference that names
    # a container must be REFUSED, not silently repaired into "some leaf".
    # A container can hold several bodies, so guessing one would bind the
    # positioning to a face the caller never asked for.
    return candidates


def _is_robot_link_name(doc: fc.Document, name: str) -> bool:
    """Return True if ``name`` resolves to a Cross::Link (robot link)."""
    obj = doc.getObject(name)
    if obj is None:
        matches = doc.getObjectsByLabel(name)
        if len(matches) == 1:
            obj = matches[0]
    return obj is not None and is_link(obj)


def _select_link_subelement(doc: fc.Document, ref: str) -> dict[str, str]:
    """Select a subelement on the Real element of a robot link.

    ``ref`` is a subelement path in the form
    ``<real_link>.<inner_link_name>.<feature>.<subelement>`` (e.g.
    ``real_l_chassis001_.chassis001.Box.Face3``) where ``<real_link>`` is the
    Real element link (``real_l_...``) of a robot link, ``<inner_link_name>``
    is the **Name of the App::Link inside the Real element** (e.g.
    ``chassis001``, ``wheel001``) — NOT the name of the source body the link
    was filled from (e.g. ``chassis``, ``wheel``) — and the subelement is a
    face, edge, circle or vertex of the link's ``Real`` element. The path is
    tolerant: the inner link may be given by ``Name`` or ``Label``,
    intermediate levels may be omitted and the internal Real element name
    (``real_l_...``) is accepted though not needed. **The robot link itself
    (``l_...``) cannot be used as a reference** — the path must start with the
    Real element link.
    """
    parts = [p for p in ref.split('.') if p]
    if len(parts) < 2:
        raise RuntimeError(
            f'"{ref}" is not a valid reference. Use a subelement path '
            '"<real_link>.<inner_link_name>.<feature>.<subelement>" (e.g. '
            '"real_l_chassis001_.chassis001.Box.Face3") or an LCS name. '
            'The inner link name is the Name of the App::Link inside the Real '
            'element (e.g. "chassis001"), NOT the source body name.'
        )
    # A robot link (l_...) cannot be a reference: the path must start with
    # the Real element link (real_l_...).
    if _is_robot_link_name(doc, parts[0]):
        try:
            real_name = _find_link_real_element(_resolve_link(parts[0])).Name
        except RuntimeError:
            real_name = f'real_{parts[0]}_'
        raise RuntimeError(
            f'"{ref}" starts with the robot link "{parts[0]}". A robot link '
            'cannot be a reference. Use the Real element link path instead: '
            '"<real_link>.<inner_link_name>.<feature>.<subelement>" (e.g. '
            f'"{real_name}.<inner_link_name>.<Face|Edge|VertexN>").'
        )
    link_obj = None
    real_link = None
    # The first part must be the Real element link (real_l_...) or an object
    # inside the Real element tree (the App::Part wrapper, a body, a feature).
    for candidate in doc.Objects:
        if not is_link(candidate):
            continue
        try:
            real = _find_link_real_element(candidate)
        except RuntimeError:
            continue
        if real.Name == parts[0] or real.Label == parts[0]:
            link_obj, real_link = candidate, real
            break
    if link_obj is None:
        link_obj, real_link = _find_link_by_real_tree(doc, parts[0])
    if link_obj is None or real_link is None:
        raise RuntimeError(
            f'"{ref}" is not a valid reference: "{parts[0]}" is not the Real '
            'element link of any robot link. Use '
            '"<real_link>.<inner_link_name>.<feature>.<subelement>" (e.g. '
            '"real_l_chassis001_.chassis001.Box.Face3") or an LCS name.'
        )
    candidates = _subelement_path_candidates(doc, real_link, ref, link_obj)
    reasons: list[str] = []
    for candidate in candidates:
        owner, reason, shape_type = _verify_subelement_path(
            doc, real_link, candidate,
        )
        if owner is None:
            reasons.append(f'{candidate}: {reason}')
            continue
        # The candidate is geometrically sound: FreeCAD can now build the
        # attachment. Selection is only a side effect for the positioning call.
        _try_select_subelement(doc, real_link.Name, candidate)
        return {
            'object': real_link.Name,
            'subelement': candidate,
            'link': link_obj.Name,
            'support': f'{owner.Name}.{candidate.rsplit(".", 1)[-1]}',
            'shape_type': shape_type,
        }
    try:
        fcgui.Selection.removeSelection(doc.Name, real_link.Name)
    except Exception:  # noqa: BLE001
        pass
    wrapper = _real_link_wrapper(real_link)
    wrapper_name = wrapper.Name if wrapper is not None else '<inner_link_name>'
    inner_name = None
    if wrapper is not None:
        for child in getattr(wrapper, 'Group', []):
            if is_freecad_link(child):
                inner_name = child.Name
                break
    leaves = _subelement_path_summary(doc, real_link)
    example = (
        f'{real_link.Name}.{inner_name or wrapper_name}.<shape_object>.Face1'
    )
    raise RuntimeError(
        f'Cannot use "{ref}" as a positioning reference on the Real element '
        f'of link "{link_obj.Name}": no candidate resolves to a real face, '
        'edge or vertex. A face, edge or vertex belongs to a SHAPE object, so '
        'the path must reach the shape and end with its subelement - a '
        'container has none, and naming one (e.g. "...Face53" right after a '
        'container) can never work. Use '
        f'"{example}" (e.g. "{real_link.Name}.{inner_name or wrapper_name}'
        f'.Vertex1" only if the shape really has vertices). {leaves}. '
        f'Rejected paths: {"; ".join(reasons)}.'
    )


def _select_reference(doc: fc.Document, ref: str) -> dict[str, str]:
    """Add a positioning reference (orienteer) to the FreeCAD selection.

    A reference for the Set Placement tools is either:
    - an LCS object (by ``Name`` or ``Label``), or
    - a subelement (face, edge, circle or vertex) of the ``Real`` element of
      a robot link, given as
      ``<real_link>.<inner_link_name>.<feature>.<subelement>``, e.g.
      ``real_l_chassis001_.chassis001.Box.Face3``. ``<inner_link_name>`` is
      the **Name of the App::Link inside the Real element** (e.g.
      ``chassis001``, ``wheel001``) — NOT the source body name (e.g.
      ``chassis``, ``wheel``).

    A robot link itself cannot be a reference.
    """
    try:
        obj = _resolve_object(ref)
    except RuntimeError:
        return _select_link_subelement(doc, ref)
    if is_lcs(obj):
        fcgui.Selection.addSelection(doc.Name, obj.Name)
        return {'object': obj.Name, 'subelement': ''}
    raise RuntimeError(
        f'"{ref}" cannot be used as a reference. A robot link (or any whole '
        'object) is not allowed: use a face, edge, vertex or circle of the '
        'Real element of a robot link in the form '
        '"<real_link>.<inner_link_name>.<feature>.<subelement>" (e.g. '
        '"real_l_chassis001_.chassis001.Box.Face3"), or an LCS. The inner '
        'link name is the Name of the App::Link inside the Real element '
        '(e.g. "chassis001"), NOT the source body name.'
    )


def _is_lidar_sensor(obj: fc.DocumentObject) -> bool:
    """Return True if `obj` is a sensor whose type is a lidar (e.g. `gpu_lidar`)."""
    return 'lidar' in str(getattr(obj, 'attr_type', '') or '').lower()


def set_placement_between(
    target: str,
    ref1: str,
    ref2: str,
    move: str = 'leaf',
) -> dict[str, Any]:
    """Snap two neighbouring links together by joining ``ref2`` (child) onto
    ``ref1`` (parent) **by their centers**. Default positioning method.

    NEVER on a link hosting a camera or similar forward-looking sensor — use
    ``set_placement_between_sensor_link_and_parent``. A link hosting only a
    HORIZONTAL lidar IS positioned here, then its parent joint is turned about Z.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        target_obj = _resolve_object(target)
        # A link that hosts a forward-looking sensor (a "sensor link", camera or
        # similar) must NOT be joined with this tool: it needs the
        # sensor-specific orientation applied by
        # set_placement_between_sensor_link_and_parent. A link that
        # hosts only lidar(s) IS positioned with this tool (see the docstring).
        non_lidar_sensors = [
            child for child in _link_sensors(target_obj)
            if not _is_lidar_sensor(child)
        ]
        if is_link(target_obj) and non_lidar_sensors:
            raise RuntimeError(
                f'"{target}" hosts a forward-looking sensor (a camera or '
                'similar) and is therefore a sensor link. Such a sensor link '
                'must be connected to its parent link ONLY with '
                'set_placement_between_sensor_link_and_parent, never '
                'with set_placement_between. (A link hosting only a lidar '
                'mounted horizontally to scan around is the exception and IS '
                'positioned with set_placement_between.)',
            )
        # set_placement_fast reads the selection: select only the two
        # orienteers (ref1, ref2); the target is NOT selected.
        fcgui.Selection.clearSelection()
        ref1_info = _select_reference(doc, ref1)
        ref2_info = _select_reference(doc, ref2)
        with _transaction(doc, 'MCP: set placement between'):
            if move == 'child_branch':
                result = set_placement_fast(child_branch_to_parent_tree=True)
            elif move == 'parent_tree':
                result = set_placement_fast(parent_tree_to_child_branch=True)
            elif move == 'leaf':
                result = set_placement_fast()
            else:
                raise RuntimeError(
                    f'Unknown move "{move}". Use "leaf" (default), '
                    '"child_branch" or "parent_tree".',
                )
        fcgui.Selection.clearSelection()
        if result is False:
            raise RuntimeError('set_placement_fast failed. Check the selection order and link chain.')
        return {
            'status': 'ok',
            'target': target_obj.Name,
            'move': move,
            'ref1': ref1_info,
            'ref2': ref2_info,
        }

    return run_on_main_thread(_impl)


def rotate_object(object_name: str, axis: str = 'z', angle_deg: float = 45.0) -> dict[str, Any]:
    """Rotate a joint Origin, link MountedPlacement or LCS about an axis."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        obj = _resolve_object(object_name)
        fcgui.Selection.clearSelection()
        fcgui.Selection.addSelection(doc.Name, obj.Name)
        with _transaction(doc, 'MCP: rotate object'):
            if axis == 'x':
                ok = rotate_origin(x=angle_deg)
            elif axis == 'y':
                ok = rotate_origin(y=angle_deg)
            elif axis == 'z':
                ok = rotate_origin(z=angle_deg)
            else:
                raise RuntimeError(f'Unknown axis "{axis}". Use x, y or z.')
        fcgui.Selection.clearSelection()
        if not ok:
            raise RuntimeError('rotate_origin failed. Select a joint, link or LCS.')
        return {'status': 'ok', 'object': obj.Name, 'axis': axis, 'angle_deg': angle_deg}

    return run_on_main_thread(_impl)


def create_lcs(link: str, subelement: str = '') -> dict[str, Any]:
    """Create an LCS on a face/edge/circle/vertex of a link Real element.

    ONLY on explicit user request. ``subelement`` uses the reference path
    (``real_l_chassis001_.chassis001.Box.Face3``); short forms
    (``chassis001.Box.Face3``, ``Box.Face3``) are accepted, empty = Real origin.
    A robot link (``l_...``) is rejected.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        link_obj = _resolve_link(link)
        real_link = _find_link_real_element(link_obj)
        # Select the subelement on the Real element. The path is tolerant to
        # Name/Label mixups and missing intermediate levels (see
        # _subelement_path_candidates).
        fcgui.Selection.clearSelection()
        selected = ''
        if subelement:
            sub_parts = [p for p in subelement.split('.') if p]
            if sub_parts and _is_robot_link_name(doc, sub_parts[0]):
                raise RuntimeError(
                    f'"{subelement}" starts with the robot link '
                    f'"{sub_parts[0]}". A robot link cannot be used in a '
                    'subelement path. Use the Real element link path instead: '
                    '"<real_link>.<body>.<subelement>" (e.g. '
                    '"real_l_...").'
                )
            candidates = _subelement_path_candidates(
                doc, real_link, subelement, link_obj,
            )
            reasons: list[str] = []
            for candidate in candidates:
                owner, reason, _shape_type = _verify_subelement_path(
                    doc, real_link, candidate,
                )
                if owner is None:
                    reasons.append(f'{candidate}: {reason}')
                    continue
                if _try_select_subelement(doc, real_link.Name, candidate):
                    selected = candidate
                break
            if not selected:
                try:
                    fcgui.Selection.removeSelection(doc.Name, real_link.Name)
                except Exception:  # noqa: BLE001
                    pass
                raise RuntimeError(
                    f'Cannot use subelement "{subelement}" on the Real '
                    f'element of link "{link_obj.Name}": it does not resolve '
                    'to a real face, edge or vertex of a shape object. A '
                    'container has no faces, edges or vertices, so the path '
                    'must reach the shape and end with its subelement. Use '
                    f'"{real_link.Name}.<shape_object>.<Face|Edge|VertexN>". '
                    f'{_subelement_path_summary(doc, real_link)}. '
                    f'Rejected paths: {"; ".join(reasons)}.'
                )
        else:
            fcgui.Selection.addSelection(doc.Name, real_link.Name)
        sel = fcgui.Selection.getSelectionEx('', 0)
        if not sel:
            raise RuntimeError('Failed to select the Real element subelement.')
        orienteer = sel[0]
        with _transaction(doc, 'MCP: create LCS'):
            lcs, body_lcs_wrapper, lcs_placement, doc_of_lcs = make_lcs_at_link_body(
                orienteer,
                delete_created_objects=False,
                deactivate_after_map_mode=True,
            )
        fcgui.Selection.clearSelection()
        return {
            'status': 'ok',
            'lcs': lcs.Name,
            'lcs_label': lcs.Label,
            'wrapper': body_lcs_wrapper.Name,
            'link': link_obj.Name,
            'subelement': selected,
        }

    return run_on_main_thread(_impl)


def set_placement_vision_mode(robot: str = '') -> dict[str, Any]:
    """Show only Real elements, hide Visual and Collision (call before
    positioning). Empty ``robot`` = all robots."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        if robot:
            robots = [_resolve_robot(robot)]
        else:
            robots = [o for o in doc.Objects if is_robot(o)]
        if not robots:
            raise RuntimeError('No robot found in the active document.')
        updated = []
        for robot_obj in robots:
            links = robot_obj.Proxy.get_links()
            for link in links:
                vobj = getattr(link, 'ViewObject', None)
                if vobj is None:
                    continue
                vobj.ShowReal = True
                vobj.ShowVisual = False
                vobj.ShowCollision = False
                updated.append(link.Name)
        doc.recompute()
        return {
            'status': 'ok',
            'robots': [r.Name for r in robots],
            'links': updated,
        }

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Material / inertia tools
# ---------------------------------------------------------------------------


def _find_material_card(name: str) -> Optional[str]:
    """Find a .FCMat material card by name (e.g. ``ABS-Generic``).

    Searches the workbench ``resources/materials`` directory and FreeCAD's
    built-in material libraries. Returns the card path or ``None``.
    """
    if not name:
        return None
    candidates = [name]
    if not name.endswith('.FCMat'):
        candidates.append(f'{name}.FCMat')
    wb_root = Path(__file__).resolve().parents[3]
    search_dirs = [
        wb_root / 'resources' / 'materials',
        Path(fc.getHomePath()) / 'Mod' / 'Material' / 'resources' / 'Materials',
        Path(fc.getHomePath()) / 'Mod' / 'Material',
    ]
    for search_dir in search_dirs:
        if not search_dir.is_dir():
            continue
        for root, _dirs, files in os.walk(search_dir):
            for candidate in candidates:
                if candidate in files:
                    return os.path.join(root, candidate)
    return None


def set_material(
    object_name: str,
    material_card_path: Optional[str] = None,
    density: Optional[float] = None,
    card_name: Optional[str] = None,
) -> dict[str, Any]:
    """Set the material of a link or robot.

    ``material_card_path`` may be a path to a ``.FCMat`` file or just a material
    name (e.g. ``ABS-Generic``); a name is looked up in the workbench resources
    and FreeCAD material libraries. ``density`` is optional: if not given, it is
    read from the card. ``card_name`` is optional.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        obj = _resolve_object(object_name)
        if not (is_link(obj) or is_robot(obj)):
            raise RuntimeError(f'Object "{object_name}" is not a Cross::Link or Cross::Robot.')
        resolved_path = material_card_path
        if resolved_path and not os.path.isfile(resolved_path):
            # Treat the value as a material name and try to locate the card.
            resolved_path = _find_material_card(resolved_path)
            if resolved_path is None:
                raise RuntimeError(
                    f'Material card not found: "{material_card_path}". '
                    'Provide a valid .FCMat path or a known material name.',
                )
        with _transaction(doc, 'MCP: set material'):
            if resolved_path:
                obj.MaterialCardPath = resolved_path
                if card_name:
                    obj.MaterialCardName = card_name
                else:
                    obj.MaterialCardName = Path(resolved_path).stem
                # Try to read density from the card.
                try:
                    from importFCMat import read as read_fcmat
                    data = read_fcmat(resolved_path)
                    if 'Density' in data:
                        obj.MaterialDensity = data['Density']
                except Exception:  # noqa: BLE001
                    pass
                if density is not None:
                    obj.MaterialDensity = f'{density} kg/m^3'
            elif density is not None:
                if density <= 0.0:
                    raise RuntimeError('Density must be strictly positive.')
                obj.MaterialDensity = f'{density} kg/m^3'
                if card_name:
                    obj.MaterialCardName = card_name
            else:
                raise RuntimeError('Provide either material_card_path or density.')
        return {
            'status': 'ok',
            'object': obj.Name,
            'MaterialCardPath': getattr(obj, 'MaterialCardPath', ''),
            'MaterialCardName': getattr(obj, 'MaterialCardName', ''),
            'MaterialDensity': getattr(obj, 'MaterialDensity', ''),
        }

    return run_on_main_thread(_impl)


def calculate_mass_and_inertia(robot_or_link_labels: list[str]) -> dict[str, Any]:
    """Calculate mass, inertia and center of mass for links of a robot.

    Accepts a robot Label or a list of link Labels (Name accepted as fallback).
    """

    def _impl() -> dict[str, Any]:
        from ..ui.command_calculate_mass_and_inertia import _CalculateMassAndInertiaCommand

        doc = _active_doc()
        objs = [_resolve_object(n) for n in robot_or_link_labels]
        # Reuse the command's Activated logic by temporarily setting the
        # selection to the resolved objects.
        fcgui.Selection.clearSelection()
        for o in objs:
            fcgui.Selection.addSelection(doc.Name, o.Name)
        cmd = _CalculateMassAndInertiaCommand()
        cmd.Activated()
        fcgui.Selection.clearSelection()
        return {'status': 'ok', 'processed': [o.Name for o in objs]}

    return run_on_main_thread(_impl)


def set_joint_values(robot: str, values: dict[str, float]) -> dict[str, Any]:
    """Set joint values of a robot.

    ``values`` maps joint ROS names (or Labels) to degrees (revolute) or mm
    (prismatic).
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robot_obj = _resolve_robot(robot)
        # Map names to joint objects.
        joints = robot_obj.Proxy.get_joints()
        by_name = {j.Name: j for j in joints}
        by_label = {j.Label: j for j in joints}
        by_ros = {}
        for j in joints:
            try:
                from ..wb_utils import ros_name
                by_ros[ros_name(j)] = j
            except Exception:  # noqa: BLE001
                pass
        joint_values = {}
        for key, val in values.items():
            joint = by_name.get(key) or by_label.get(key) or by_ros.get(key)
            if joint is None:
                raise RuntimeError(f'Joint "{key}" not found in robot "{robot}".')
            joint_values[joint] = val
        with _transaction(doc, 'MCP: set joint values'):
            robot_obj.Proxy.set_joint_values(joint_values)
        return {'status': 'ok', 'robot': robot_obj.Name, 'values': values}

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Controllers and broadcasters (ros2_control)
# ---------------------------------------------------------------------------


def _resolve_controller(name: str) -> fc.DocumentObject:
    obj = _resolve_object(name)
    if not (is_controller(obj) or is_broadcaster(obj)):
        raise RuntimeError(f'Object "{name}" is not a Cross::Controller or Cross::Broadcaster.')
    return obj


def _find_controller_entry(
    type_name: str,
) -> tuple[Optional[dict], Optional[str]]:
    """Resolve a controller type, returning ``(controller_data, kind)``.

    ``type_name`` may be the ROS controller name (e.g. ``diff_drive_controller``)
    or the plugin class full name. ``kind`` is ``'controllers'`` or
    ``'broadcasters'`` (i.e. one of the ``get_controllers_data()`` keys).
    ``(None, None)`` is returned when nothing matches.
    """
    data = get_controllers_data()
    kinds = ('controllers', 'broadcasters')
    for kind in kinds:
        if type_name in data.get(kind, {}):
            return data[kind][type_name], kind
    for kind in kinds:
        for controller_data in data.get(kind, {}).values():
            if controller_data['controller_plugin_class_name'] == type_name:
                return controller_data, kind
    # Tolerate a "name (controller)" / "name (broadcaster)" suffix.
    base = type_name.replace(' (controller)', '').replace(' (broadcaster)', '')
    if base != type_name:
        return _find_controller_entry(base)
    return None, None


def _find_controller_data(type_name: str) -> Optional[dict]:
    """Resolve a controller type by ROS name or plugin class name."""
    return _find_controller_entry(type_name)[0]


def _controller_info(obj: fc.DocumentObject) -> dict[str, Any]:
    """Return ``_obj_basic_info(obj)`` plus controller/broadcaster details."""
    info = _obj_basic_info(obj)
    info['Kind'] = 'broadcaster' if is_broadcaster(obj) else 'controller'
    info['PluginClassName'] = getattr(obj, 'plugin_class_name', '')
    info['ControllerName'] = ros_name(obj)
    return info


def _iter_controller_parameters(controller_data: dict) -> Iterator[dict[str, Any]]:
    """Yield the flattened leaf parameters of a controller with metadata."""
    for full_name, param in controller_data.get('parameters_flatten', {}).items():
        if not isinstance(param, dict) or 'type_fc' not in param:
            continue
        yield {
            'full_name': full_name,
            'type_fc': param.get('type_fc', ''),
            'type': param.get('type', ''),
            'default_value': param.get('default_value'),
            'description': param.get('description', ''),
        }


def _fc_type(name: str) -> tuple[type, ...]:
    """Return ``FreeCAD.<name>`` as an isinstance-compatible tuple.

    The attribute is a class, but resolving it defensively keeps
    ``_json_safe`` from raising on a FreeCAD build that exposes it as
    something else. An unresolvable name yields an empty tuple, i.e. the
    ``isinstance`` check never matches.
    """
    cls = getattr(fc, name, None)
    return (cls,) if isinstance(cls, type) else ()


def _json_safe(value: Any) -> Any:
    """Convert a FreeCAD value to a JSON-serializable one.

    Link/joint parameters hold ``DocumentObject`` (``FeaturePython``)
    instances, and properties may hold vectors, placements or quantities.
    None of those can be encoded by the MCP SDK's pydantic serializer, so
    returning one as-is makes the tool crash with
    ``PydanticSerializationError: Unable to serialize unknown type:
    <class 'FeaturePython'>``.

    Document objects are reduced to their ``Name`` — exactly what the caller
    passes back to ``set_controller_parameter`` and the other tools.
    Containers are converted recursively; numbers (including numpy scalars)
    stay numbers; any remaining FreeCAD type falls back to its string
    representation.
    """
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_json_safe(item) for item in value]
    # ``Placement`` must be checked before the vector branch: it has no flat
    # coordinates, only ``Base`` and ``Rotation``.
    if isinstance(value, _fc_type('Placement')):
        return _placement_to_dict(value)
    if isinstance(value, _fc_type('Vector')):
        return [value.x, value.y, value.z]
    # Link/joint parameters (FeaturePython, Part::Feature, ...).
    if hasattr(value, 'Name') and hasattr(value, 'TypeId'):
        return value.Name
    # ``Base.Quantity`` (a length, an angle, ...): report the plain number in
    # model units (millimetres / degrees) instead of the formatted string.
    magnitude = getattr(value, 'Value', None)
    if isinstance(magnitude, (int, float)) and not isinstance(magnitude, bool):
        return float(magnitude)
    # numpy scalars (``numpy.float64``, ...) from the geometry helpers.
    item = getattr(value, 'item', None)
    if callable(item):
        try:
            scalar = item()
        except Exception:  # noqa: BLE001 - not a numpy scalar.
            pass
        else:
            if isinstance(scalar, (bool, int, float, str)):
                return scalar
    # Enumerations and any other FreeCAD type.
    return str(value)


def _coerce_parameter_value(prop_type: str, value: Any) -> Any:
    """Coerce a JSON value to the Python type expected by a FreeCAD property."""
    if prop_type in ('App::PropertyLinkGlobal',):
        return _resolve_object(value) if isinstance(value, str) else value
    if prop_type in ('App::PropertyLinkListGlobal',):
        if isinstance(value, str):
            value = [value]
        return [_resolve_object(v) if isinstance(v, str) else v for v in value]
    if prop_type == 'App::PropertyBool':
        if isinstance(value, str):
            return value.strip().lower() in ('1', 'true', 'yes', 'on')
        return bool(value)
    if prop_type == 'App::PropertyInteger':
        return int(value)
    if prop_type == 'App::PropertyFloat':
        return float(value)
    if prop_type == 'App::PropertyVector':
        if isinstance(value, str):
            return fc.Vector(*[float(v) for v in value.replace(',', ' ').split()])
        return fc.Vector(*value)
    if prop_type == 'App::PropertyPosition':
        if isinstance(value, str):
            return fc.Vector(*[float(v) for v in value.replace(',', ' ').split()])
        return fc.Vector(*value)
    if prop_type in (
        'App::PropertyString',
        'App::PropertyStringList',
        'App::PropertyIntegerList',
        'App::PropertyFloatList',
        'App::PropertyBoolList',
    ):
        return value
    return value


def list_controller_types() -> dict[str, Any]:
    """List the available controllers and broadcasters (ros2_control) to add."""

    def _impl() -> dict[str, Any]:
        data = get_controllers_data()

        def _summarize(kind: str) -> list[dict[str, Any]]:
            result = []
            for name, controller_data in data.get(kind, {}).items():
                result.append({
                    'name': name,
                    'description': controller_data.get('description', ''),
                    'plugin_class_name': controller_data.get('controller_plugin_class_name', ''),
                    'parameter_count': len(
                        [p for p in _iter_controller_parameters(controller_data)],
                    ),
                })
            return sorted(result, key=lambda item: item['name'])

        return {
            'controllers': _summarize('controllers'),
            'broadcasters': _summarize('broadcasters'),
        }

    return run_on_main_thread(_impl)


def create_controller(
    robot: str,
    type: str,
    name: str = '',
    kind: str = 'controller',
) -> dict[str, Any]:
    """Add a controller (or broadcaster) to a robot.

    ``type`` is the ROS controller name (e.g. ``joint_state_broadcaster``,
    ``diff_drive_controller``) or its plugin class full name. ``kind`` is
    ``'controller'`` or ``'broadcaster'``. ``name`` overrides the Label.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robot_obj = _resolve_robot(robot)
        controller_data, data_kind = _find_controller_entry(type)
        if controller_data is None:
            raise RuntimeError(
                f'Controller type "{type}" not found. '
                'Use list_controller_types() to see the available types.',
            )
        is_broadcaster_type = kind == 'broadcaster' or data_kind == 'broadcasters'
        with _transaction(doc, 'MCP: create controller'):
            if is_broadcaster_type:
                controller = make_broadcaster(controller_data, doc=doc)
            else:
                controller = make_controller(controller_data, doc=doc)
            if controller is None:
                raise RuntimeError(
                    f'Failed to create controller of type "{type}".',
                )
            if name:
                controller.Label = name
            robot_obj.addObject(controller)
        return _controller_info(controller)

    return run_on_main_thread(_impl)


def list_controller_parameters(controller: str) -> dict[str, Any]:
    """List the configurable parameters of a controller on a robot."""

    def _impl() -> dict[str, Any]:
        controller_obj = _resolve_controller(controller)
        controller_data = _find_controller_data(getattr(controller_obj, 'plugin_class_name', ''))
        info = _controller_info(controller_obj)
        parameters = []
        if controller_data is not None:
            for param in _iter_controller_parameters(controller_data):
                full_name = param['full_name']
                entry = dict(param)
                if hasattr(controller_obj, full_name):
                    try:
                        # Link/joint parameters hold DocumentObject
                        # (FeaturePython) instances, which the MCP SDK's
                        # pydantic serializer cannot encode. Reduce them (and
                        # any other FreeCAD type) to a JSON-safe value.
                        entry['current_value'] = _json_safe(
                            getattr(controller_obj, full_name),
                        )
                    except Exception:  # noqa: BLE001
                        entry['current_value'] = None
                parameters.append(entry)
        info['parameters'] = parameters
        return info

    return run_on_main_thread(_impl)


def set_controller_parameter(
    controller: str,
    parameter: str,
    value: Any,
) -> dict[str, Any]:
    """Set a single parameter of a controller on a robot.

    ``parameter`` is the full parameter name (nested names joined with
    ``'___'``). For link/joint parameters pass the object name (Name or Label)
    or a list of names. Distance parameters are in **metres** unless the
    parameter's description says otherwise — convert the model measurement first
    (see ``description`` in ``list_controller_parameters``).
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        controller_obj = _resolve_controller(controller)
        if not hasattr(controller_obj, parameter):
            raise RuntimeError(
                f'Parameter "{parameter}" not found on "{controller}". '
                'Use list_controller_parameters() to see the available parameters.',
            )
        prop_type = controller_obj.getTypeIdOfProperty(parameter)
        with _transaction(doc, 'MCP: set controller parameter'):
            setattr(controller_obj, parameter, _coerce_parameter_value(prop_type, value))
        return {
            'status': 'ok',
            'controller': controller_obj.Name,
            'parameter': parameter,
            'property_type': prop_type,
        }

    return run_on_main_thread(_impl)


def set_controller_parameters(
    controller: str,
    values: dict[str, Any],
) -> dict[str, Any]:
    """Set several parameters of a controller on a robot.

    ``values`` maps parameter full names to values.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        controller_obj = _resolve_controller(controller)
        missing = [name for name in values if not hasattr(controller_obj, name)]
        if missing:
            raise RuntimeError(
                'Parameters not found on "' + controller + '": '
                + ', '.join(missing) + '. '
                'Use list_controller_parameters() to see the available parameters.',
            )
        with _transaction(doc, 'MCP: set controller parameters'):
            for name, value in values.items():
                prop_type = controller_obj.getTypeIdOfProperty(name)
                setattr(controller_obj, name, _coerce_parameter_value(prop_type, value))
        return {'status': 'ok', 'controller': controller_obj.Name, 'values': values}

    return run_on_main_thread(_impl)


def get_robot_controllers(robot: str) -> dict[str, Any]:
    """List the controllers and broadcasters present on a robot."""

    def _impl() -> dict[str, Any]:
        robot_obj = _resolve_robot(robot)
        controllers = [
            _controller_info(obj) for obj in (robot_obj.Proxy.get_controllers() or [])
        ]
        broadcasters = [
            _controller_info(obj) for obj in (robot_obj.Proxy.get_broadcasters() or [])
        ]
        return {
            'robot': robot_obj.Name,
            'controllers': controllers,
            'broadcasters': broadcasters,
        }

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Sensors
# ---------------------------------------------------------------------------


#: Glue used to join the parts of a nested sensor parameter full name.
_SENSOR_PARAM_GLUE = wb_constants.ROS2_CONTROLLERS_PARAM_FULL_NAME_GLUE


def _link_sensors(link_obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the sensors hosted by a link (a "sensor link").

    A link-attached sensor is added to the link's ``Group`` by
    ``create_sensor``; ``OutList`` is checked as a fallback for documents
    written by older versions.
    """
    sensors = [
        child for child in list(getattr(link_obj, 'Group', []) or [])
        if is_sensor(child)
    ]
    if sensors:
        return sensors
    return [
        child for child in list(getattr(link_obj, 'OutList', []) or [])
        if is_sensor(child)
    ]


def _resolve_sensor(name: str) -> fc.DocumentObject:
    """Resolve a sensor by Name/Label, or by the link that hosts it.

    Agents naturally pass the **sensor link** (e.g. ``l_camera001``) rather
    than the sensor object itself, so a ``Cross::Link`` is accepted and its
    hosted sensor is returned. A forward-looking (non-lidar) sensor is
    preferred when the link hosts several.
    """
    obj = _resolve_object(name)
    if is_sensor(obj):
        return obj
    if is_link(obj):
        sensors = _link_sensors(obj)
        if sensors:
            forward_looking = [s for s in sensors if not _is_lidar_sensor(s)]
            return (forward_looking or sensors)[0]
        raise RuntimeError(
            f'Link "{name}" hosts no sensor. Create one first with '
            f'create_sensor("{name}", "<sensor type>"); see '
            'list_sensor_types() for the available types.',
        )
    raise RuntimeError(
        f'Object "{name}" is not a Cross::Sensor (nor a Cross::Link hosting '
        'one). Pass the sensor object or its sensor link.',
    )


def _find_sensor_entry(
    type_name: str,
) -> tuple[Optional[dict], Optional[str]]:
    """Resolve a sensor type, returning ``(sensor_data, sensor_dir_name)``.

    ``sensor_dir_name`` is the directory a sensor can be attached to:
    ``'link'`` or ``'joint'`` (and any future directory such as ``'robot'``).
    ``(None, None)`` is returned when nothing matches.
    """
    data = get_sensors_data()
    for sensor_dir_name, sensor_dir in data.items():
        if not isinstance(sensor_dir, dict):
            continue
        for sensor_name, sensor_data in sensor_dir.items():
            if sensor_name == type_name:
                return sensor_data, sensor_dir_name
    # Tolerate a "name (link)" / "name (joint)" suffix.
    base = type_name
    for suffix in (' (link)', ' (joint)', ' (robot)'):
        base = base.replace(suffix, '')
    if base != type_name:
        return _find_sensor_entry(base)
    return None, None


def _find_sensor_data(type_name: str) -> Optional[dict]:
    """Resolve a sensor type by name."""
    return _find_sensor_entry(type_name)[0]


def _sensor_info(obj: fc.DocumentObject) -> dict[str, Any]:
    """Return ``_obj_basic_info(obj)`` plus sensor details."""
    info = _obj_basic_info(obj)
    info['SensorName'] = ros_name(obj)
    info['SensorType'] = getattr(obj, 'attr_type', '')
    # ``is_sensor_link``/``is_sensor_joint`` also recognise objects created
    # with ``fpo`` (``Proxy.Type``), not only the old ``_Type`` property.
    info['IsLinkSensor'] = is_sensor_link(obj)
    info['IsJointSensor'] = is_sensor_joint(obj)
    parts = []
    for parent in getattr(obj, 'InList', []):
        if is_link(parent) or is_joint(parent) or is_robot(parent):
            parts.append({'name': parent.Name, 'type': getattr(parent, '_Type', '')})
    info['AttachedTo'] = parts
    return info


def list_sensor_types() -> dict[str, Any]:
    """List the available sensors to add, grouped by the element they attach to."""

    def _impl() -> dict[str, Any]:
        data = get_sensors_data()

        def _summarize(sensor_dir: dict) -> list[dict[str, Any]]:
            result = []
            for name, sensor_data in sensor_dir.items():
                if not isinstance(sensor_data, dict):
                    continue
                result.append({
                    'name': name,
                    'type': sensor_data.get('type', ''),
                    'description': sensor_data.get('description', ''),
                })
            return sorted(result, key=lambda item: item['name'])

        return {
            sensor_dir_name: _summarize(sensor_dir)
            for sensor_dir_name, sensor_dir in data.items()
            if isinstance(sensor_dir, dict)
        }

    return run_on_main_thread(_impl)


def create_sensor(
    element: str,
    type: str,
    name: str = '',
) -> dict[str, Any]:
    """Add a sensor to a ``Cross::Link``, ``Cross::Joint`` or ``Cross::Robot``.

    On a **joint** it needs no position. On a **link** it becomes a child sensor
    link that must ALREADY be connected to the parent by a joint; position it
    with ``set_placement_between_sensor_link_and_parent`` (camera / vertical
    lidar) or ``set_placement_between`` + a Z rotation of its parent joint
    (horizontal lidar). Never create an existing sensor link again.

    EVERY sensor needs its OWN link: the field of view is aimed through the
    parent joint, so two sensors on one link cannot be oriented independently.
    CREATE that dedicated link first (``create_link`` + a ``fixed``
    ``create_joint`` to the parent) and pass it as ``element``; one sensor costs
    one extra link.
    Nothing may stand in front of a sensor — check the free space in the look
    direction (all around for a 360° lidar).
    """
    doc = _active_doc()

    def _impl() -> dict[str, Any]:
        parent = _resolve_object(element)
        if not (is_link(parent) or is_joint(parent) or is_robot(parent)):
            raise RuntimeError(
                f'Object "{element}" is not a Cross::Link, Cross::Joint or '
                'Cross::Robot.',
            )
        sensor_data, sensor_dir_name = _find_sensor_entry(type)
        if sensor_data is None:
            raise RuntimeError(
                f'Sensor type "{type}" not found. '
                'Use list_sensor_types() to see the available types.',
            )
        if sensor_dir_name == 'link' and not is_link(parent):
            raise RuntimeError(
                f'Sensor "{type}" attaches to a link; "{element}" is not a '
                'Cross::Link. Select a link (the sensor will be its child '
                'sensor link), or choose a joint sensor type.',
            )
        if sensor_dir_name == 'joint' and not is_joint(parent):
            raise RuntimeError(
                f'Sensor "{type}" attaches to a joint; "{element}" is not a '
                'Cross::Joint. Select a joint, or choose a link sensor type.',
            )
        with _transaction(doc, 'MCP: create sensor'):
            sensor = make_sensor(sensor_data, sensor_dir_name, doc=doc)
            if sensor is None:
                raise RuntimeError(
                    f'Failed to create sensor of type "{type}".',
                )
            if name:
                sensor.Label = name
            parent.addObject(sensor)
        return _sensor_info(sensor)

    return run_on_main_thread(_impl)


def set_placement_between_sensor_link_and_parent(
    sensor: str,
    ref_parent: str,
    ref_sensor: str,
) -> dict[str, Any]:
    """Connect a link-attached forward-looking sensor to its parent link.

    ``sensor`` is the sensor object OR its sensor link. The ONLY tool for a
    camera-like sensor link (never ``set_placement_between``). Joins the two
    references by their centers and turns the sensor link's parent joint so the
    sensor's front follows its local X (look direction). The ROLL about X is not
    set: rotate the joint about X until Z points up relative to the parent part,
    verifying X/Y/Z by the labels of ``get_snapshot('<joint>')``; if it looks the
    OPPOSITE way, rotate 180 deg about Y. Joint sensors are rejected; a
    HORIZONTAL lidar uses ``set_placement_between`` + a Z rotation.
    """
    doc = _active_doc()

    def _impl() -> dict[str, Any]:
        sensor_obj = _resolve_sensor(sensor)
        if is_sensor_joint(sensor_obj):
            raise RuntimeError(
                f'Sensor "{sensor_obj.Name}" is attached to a joint and needs '
                'no position; this tool only applies to link sensors.',
            )
        if not is_sensor_link(sensor_obj):
            raise RuntimeError(
                f'Object "{sensor_obj.Name}" is not a link sensor '
                '(Cross::SensorLink); this tool only applies to link sensors.',
            )
        fcgui.Selection.clearSelection()
        ref1_info = _select_reference(doc, ref_parent)
        ref2_info = _select_reference(doc, ref_sensor)
        with _transaction(doc, 'MCP: set sensor position'):
            result = set_placement_sensor()
            if result is False:
                raise RuntimeError(
                    'set_placement_sensor failed. Check the selection order '
                    '(parent reference first, sensor reference second) and '
                    'that the sensor link and the parent link are connected '
                    'by a joint.',
                )
            joint = result[0] if isinstance(result, tuple) else None
        fcgui.Selection.clearSelection()
        sensor_link = next(
            (o for o in getattr(sensor_obj, 'InList', []) if is_link(o)),
            None,
        )
        return {
            'status': 'ok',
            'sensor': sensor_obj.Name,
            'sensor_link': sensor_link.Name if sensor_link is not None else '',
            'joint': joint.Name if joint is not None else '',
            'ref_parent': ref1_info,
            'ref_sensor': ref2_info,
        }

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Scene tools
# ---------------------------------------------------------------------------


def list_scene_objects() -> dict[str, Any]:
    """Return a JSON description of the active document's scene."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        robots = []
        links = []
        joints = []
        controllers = []
        broadcasters = []
        sensors = []
        others = []
        for obj in doc.Objects:
            if is_robot(obj):
                robots.append(_obj_basic_info(obj))
            elif is_link(obj):
                info = _obj_basic_info(obj)
                reference = _reference_paths(obj)
                if reference:
                    info['Reference'] = reference
                links.append(info)
            elif is_joint(obj):
                info = _obj_basic_info(obj)
                info['Parent'] = getattr(obj, 'Parent', '')
                info['Child'] = getattr(obj, 'Child', '')
                info['Type'] = getattr(obj, 'Type', '')
                joints.append(info)
            elif is_controller(obj):
                controllers.append(_controller_info(obj))
            elif is_broadcaster(obj):
                broadcasters.append(_controller_info(obj))
            elif is_sensor(obj):
                sensors.append(_sensor_info(obj))
            else:
                others.append(_obj_basic_info(obj))
        return {
            'document': doc.Name,
            'robots': robots,
            'links': links,
            'joints': joints,
            'controllers': controllers,
            'broadcasters': broadcasters,
            'sensors': sensors,
            'other_objects': others,
        }

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Geometry inspection helpers
# ---------------------------------------------------------------------------


def _vector_to_list(vector: fc.Vector) -> list[float]:
    """Convert a FreeCAD vector to a JSON-serializable ``[x, y, z]`` list."""
    return [vector.x, vector.y, vector.z]


def _round_floats(value: Any, ndigits: int = 2) -> Any:
    """Recursively round every float in ``value`` to ``ndigits`` decimals.

    Walks dicts, lists and tuples and rounds all ``float`` leaves, so the
    output of the inspection tools stays compact and readable. Non-float
    values (strings, ints, bools, ``None``) are returned unchanged.
    """
    if isinstance(value, bool):
        return value
    if isinstance(value, float):
        return round(value, ndigits)
    if isinstance(value, dict):
        return {key: _round_floats(item, ndigits) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_round_floats(item, ndigits) for item in value]
    return value


def _resolve_shape_object(obj: fc.DocumentObject) -> Optional[fc.DocumentObject]:
    """Return the object whose ``Shape`` holds the geometry to report.

    For a ``Cross::Link`` the geometry lives in its ``Real`` element (the
    ``App::Link`` named ``real_...``); for any other object the object itself
    is used when it has a ``Shape``. Returns ``None`` when no shape is found.
    """
    if is_link(obj):
        try:
            return _find_link_real_element(obj)
        except RuntimeError:
            pass
        # Fallback: the first Real element that carries a shape.
        for real in getattr(obj, 'Real', []):
            if hasattr(real, 'Shape'):
                return real
        return None
    if hasattr(obj, 'Shape'):
        return obj
    return None


def _ancestor_placement(obj: fc.DocumentObject) -> fc.Placement:
    """Return the ancestor transform of ``obj`` (its own placement removed).

    ``obj.Shape`` is **already placed by ``obj.Placement``**: for a box at
    ``Placement=(100,0,0)`` the shape's bound box is ``(100,0,0)-(110,20,30)``,
    i.e. the local box shifted by the object's own placement. ``obj.Placement``
    is the object's own placement, while ``getGlobalPlacement()`` returns
    ``ancestors * obj.Placement``. Removing the object's own placement leaves
    the ancestor transform, which is what must be applied on top of
    ``obj.Shape`` to reach global coordinates::

        global_point = getGlobalPlacement() * obj.Placement.inverse() * shape_point
                     = ancestors * obj.Placement * obj.Placement.inverse() * shape_point
                     = ancestors * shape_point

    The result is the identity for top-level objects and for the ``Real``
    element of a robot link, whose shape is already in global coordinates
    because the robot sets the ``App::Link`` placement.
    """
    if hasattr(obj, 'getGlobalPlacement'):
        try:
            return obj.getGlobalPlacement() * obj.Placement.inverse()
        except Exception:  # noqa: BLE001
            return fc.Placement()
    return fc.Placement()


#: Linear tolerance (mm) for the overlap check. A shared face (touch) produces
#: a zero-thickness intersection and must NOT count as an overlap.
_OVERLAP_LINEAR_TOL = 1e-6

#: Volume tolerance (mm^3). Intersections with a volume below this are
#: considered a mere touch (shared face/edge/vertex), not a real overlap.
_OVERLAP_VOLUME_TOL = 1e-6


def _placed_shape_and_ranges(
    obj: fc.DocumentObject,
) -> tuple[Optional[Any], Optional[dict[str, list[float]]]]:
    """Return ``(shape, ranges)`` for ``obj`` in global coordinates.

    ``shape`` is the object's shape (the ``Real`` element's shape for a
    ``Cross::Link``) in global coordinates and is used for the boolean solid
    test. ``ranges`` maps ``'x'``/``'y'``/``'z'`` to the global ``[min, max]``
    of the shape and is used for the axis-interval test.

    Both values are read from the document's own geometry — never from cached
    or assumed values. Returns ``(None, None)`` when the object has no shape.
    """
    shape_obj = _resolve_shape_object(obj)
    if shape_obj is None:
        return None, None
    shape = shape_obj.Shape
    # ``shape`` is already placed by ``shape_obj.Placement``; the ancestor
    # transform maps it to global coordinates (identity for the Real element
    # of a robot link; see ``_ancestor_placement``).
    ancestor = _ancestor_placement(shape_obj)
    bbox = shape.BoundBox
    corners = [
        fc.Vector(x, y, z)
        for x in (bbox.XMin, bbox.XMax)
        for y in (bbox.YMin, bbox.YMax)
        for z in (bbox.ZMin, bbox.ZMax)
    ]
    placed = [ancestor.multVec(corner) for corner in corners]
    ranges = {
        'x': [min(p.x for p in placed), max(p.x for p in placed)],
        'y': [min(p.y for p in placed), max(p.y for p in placed)],
        'z': [min(p.z for p in placed), max(p.z for p in placed)],
    }
    global_shape = shape.copy()
    try:
        if not ancestor.isIdentity():
            global_shape.transformShape(ancestor.Matrix)
    except Exception:  # noqa: BLE001
        pass
    return global_shape, ranges


def _axis_overlap(
    child_range: list[float],
    parent_range: list[float],
    tol: float,
) -> dict[str, Any]:
    """Return the overlap of two closed intervals on a single axis."""
    lo = max(child_range[0], parent_range[0])
    hi = min(child_range[1], parent_range[1])
    extent = max(0.0, hi - lo)
    return {
        'child': list(child_range),
        'parent': list(parent_range),
        'overlap_interval': [lo, hi],
        'overlap_extent': extent,
        'overlap': extent > tol,
    }


def _overlap_between(
    parent_obj: fc.DocumentObject,
    child_obj: fc.DocumentObject,
    tol: float = _OVERLAP_LINEAR_TOL,
) -> dict[str, Any]:
    """Deterministically test whether two shapes overlap in space.

    The decision is the **boolean intersection volume** of the two solids
    (``child.common(parent).Volume``), computed inside FreeCAD from the
    document geometry — not an agent-supplied value and not a bounding-box
    containment proxy. The per-axis AABB intervals and the minimum distance are
    returned as diagnostics. A shared face/edge/vertex (touch) yields a ~zero
    volume and is reported as **no overlap**.
    """
    parent_shape, parent_ranges = _placed_shape_and_ranges(parent_obj)
    child_shape, child_ranges = _placed_shape_and_ranges(child_obj)
    if parent_shape is None or child_shape is None:
        raise RuntimeError(
            f'Both "{parent_obj.Name}" and "{child_obj.Name}" must have shape '
            'geometry (a Cross::Link needs a Real element).',
        )
    axes: dict[str, Any] = {}
    overlap_axes: list[str] = []
    for axis in ('x', 'y', 'z'):
        info = _axis_overlap(child_ranges[axis], parent_ranges[axis], tol)
        axes[axis] = info
        if info['overlap']:
            overlap_axes.append(axis)
    aabb_overlap = len(overlap_axes) == 3
    common_volume = 0.0
    solid_test_ok = True
    try:
        common_volume = child_shape.common(parent_shape).Volume
    except Exception:  # noqa: BLE001
        solid_test_ok = False
    min_distance = None
    try:
        min_distance = child_shape.distToShape(parent_shape)[0]
    except Exception:  # noqa: BLE001
        min_distance = None
    if solid_test_ok:
        overlap = common_volume > _OVERLAP_VOLUME_TOL
    else:
        # Fall back to the AABB test only if the solid test failed.
        overlap = aabb_overlap and (min_distance is not None and min_distance <= tol)
    return {
        'parent': parent_obj.Name,
        'child': child_obj.Name,
        'overlap': bool(overlap),
        'common_volume': common_volume,
        'solid_test_ok': solid_test_ok,
        'aabb_overlap': aabb_overlap,
        'overlap_axes': overlap_axes,
        'min_distance': min_distance,
        'tolerance': tol,
        'axes': axes,
    }


def _face_info(
    face: Any, index: int, ancestor_placement: fc.Placement,
) -> dict[str, Any]:
    """Return the spatial description of a single face (global coordinates).

    The face is identified by its 1-based ``index`` (matching FreeCAD's
    ``Face1``, ``Face2``, ...). The description contains the centre of mass,
    the surface type, the area and the coordinates of the face's vertices, so
    the agent can understand where the face lies on the object's surface.
    ``ancestor_placement`` is applied to the shape's points (which are already
    placed by the object's own placement) to reach global coordinates.
    """
    info: dict[str, Any] = {
        'index': index,
        'name': f'Face{index}',
        'area': face.Area,
        'center_of_mass': _vector_to_list(
            ancestor_placement.multVec(face.CenterOfMass),
        ),
        'orientation': str(face.Orientation),
        'vertices': [
            _vertex_info(v, i + 1, ancestor_placement)
            for i, v in enumerate(face.Vertexes)
        ],
    }
    surface = getattr(face, 'Surface', None)
    # ``_geometry_type`` normalises the OCC class name (e.g. ``Toroid`` for a
    # torus), so the branches below match every circular surface.
    surface_type = _geometry_type(surface) if surface is not None else 'Unknown'
    info['surface_type'] = surface_type
    # Surface-specific parameters, transformed to global coordinates.
    try:
        if surface_type == 'Cylinder':
            info['axis'] = _vector_to_list(
                ancestor_placement.Rotation.multVec(surface.Axis),
            )
            info['radius'] = surface.Radius
            info['center'] = _vector_to_list(
                ancestor_placement.multVec(surface.Center),
            )
        elif surface_type == 'Sphere':
            info['radius'] = surface.Radius
            info['center'] = _vector_to_list(
                ancestor_placement.multVec(surface.Center),
            )
        elif surface_type == 'Cone':
            info['axis'] = _vector_to_list(
                ancestor_placement.Rotation.multVec(surface.Axis),
            )
            info['radius'] = surface.Radius
            info['semi_angle'] = surface.SemiAngle
            info['apex'] = _vector_to_list(
                ancestor_placement.multVec(surface.Apex),
            )
        elif surface_type == 'Torus':
            info['axis'] = _vector_to_list(
                ancestor_placement.Rotation.multVec(surface.Axis),
            )
            info['major_radius'] = surface.MajorRadius
            info['minor_radius'] = surface.MinorRadius
            info['center'] = _vector_to_list(
                ancestor_placement.multVec(surface.Center),
            )
    except Exception:  # noqa: BLE001
        pass
    return info


def _vertex_info(
    vertex: Any, index: int, ancestor_placement: fc.Placement,
) -> dict[str, Any]:
    """Return the spatial description of a single vertex (global coordinates).

    The vertex is identified by its 1-based ``index`` (matching FreeCAD's
    ``Vertex1``, ``Vertex2``, ...). ``ancestor_placement`` is applied to the
    shape's point (already placed by the object's own placement) to reach
    global coordinates.
    """
    return {
        'index': index,
        'name': f'Vertex{index}',
        'point': _vector_to_list(ancestor_placement.multVec(vertex.Point)),
    }


def _object_geometry_info(
    obj: fc.DocumentObject,
    max_internal_geometry_items: int,
) -> dict[str, Any]:
    """Return the faces and vertices of an object in global coordinates."""
    shape_obj = _resolve_shape_object(obj)
    if shape_obj is None:
        return {
            'error': (
                f'Object "{obj.Name}" has no shape geometry. For a Cross::Link '
                'make sure it has a Real element.'
            ),
        }
    shape = shape_obj.Shape
    # ``shape`` is already placed by ``shape_obj.Placement``; the ancestor
    # transform is applied on top to reach global coordinates.
    ancestor_placement = _ancestor_placement(shape_obj)
    result: dict[str, Any] = {
        'shape_object': shape_obj.Name,
        'local_placement': _placement_to_dict(shape_obj.Placement),
        'ancestor_placement': _placement_to_dict(ancestor_placement),
        'face_count': len(shape.Faces),
        'vertex_count': len(shape.Vertexes),
    }
    try:
        result['center_of_mass'] = _vector_to_list(
            ancestor_placement.multVec(shape.CenterOfGravity),
        )
    except Exception:  # noqa: BLE001
        pass
    try:
        result['volume'] = shape.Volume
        result['area'] = shape.Area
    except Exception:  # noqa: BLE001
        pass
    faces = list(shape.Faces)
    truncated = len(faces) > max_internal_geometry_items
    if truncated:
        faces = faces[:max_internal_geometry_items]
    result['faces'] = [
        _face_info(face, i + 1, ancestor_placement)
        for i, face in enumerate(faces)
    ]
    if truncated:
        result['faces_truncated'] = True
    vertices = list(shape.Vertexes)
    truncated = len(vertices) > max_internal_geometry_items
    if truncated:
        vertices = vertices[:max_internal_geometry_items]
    result['vertices'] = [
        _vertex_info(vertex, i + 1, ancestor_placement)
        for i, vertex in enumerate(vertices)
    ]
    if truncated:
        result['vertices_truncated'] = True
    return result


def _view_target(obj: fc.DocumentObject) -> Optional[Any]:
    """Return the thing that carries the ``Visibility`` flag of ``obj``.

    In the GUI this is the object's ``ViewObject``. An App-level object can
    expose ``Visibility`` directly, so it is used when no view object exists
    (headless FreeCAD reports no visibility at all — ``None``).
    """
    vobj = getattr(obj, 'ViewObject', None)
    if vobj is not None:
        return vobj
    if hasattr(obj, 'Visibility'):
        return obj
    return None


def _read_visibility(obj: fc.DocumentObject) -> Optional[bool]:
    """Return the visibility of ``obj`` (``None`` when it cannot be read)."""
    target = _view_target(obj)
    if target is None:
        return None
    try:
        return bool(target.Visibility)
    except Exception:  # noqa: BLE001 - a view provider without the property.
        return None


def _write_visibility(obj: fc.DocumentObject, visible: bool) -> Optional[bool]:
    """Set the visibility of ``obj``; return the previous value.

    ``None`` means the object has no view representation (headless FreeCAD), so
    nothing could be changed. The previous value lets a caller restore the state.
    """
    target = _view_target(obj)
    if target is None:
        return None
    previous = _read_visibility(obj)
    try:
        target.Visibility = bool(visible)
    except Exception:  # noqa: BLE001 - read-only or unsupported.
        return None
    return previous


def _visibility_info(obj: fc.DocumentObject) -> dict[str, Any]:
    """Report the visibility of ``obj`` and of the end of its build chain.

    A ``PartDesign::Body`` stores its geometry in the features of its chain and
    shows the last one (``Tip``). The Body can be visible while its ``Tip`` is
    hidden — the body then looks empty in the 3D view and in a snapshot even
    though every tool reports it as present. The two flags are therefore
    reported separately: ``visibility`` for the object and ``tip_visibility``
    for the tip (``None`` — JSON ``null`` — for an object without a tip).
    """
    info: dict[str, Any] = {'visibility': _read_visibility(obj)}
    tip = getattr(obj, 'Tip', None)
    if tip is None:
        info['tip_visibility'] = None
        return info
    info['tip'] = _obj_name(tip)
    info['tip_visibility'] = _read_visibility(tip)
    return info


def _refresh_trees_for(objects: list[fc.DocumentObject]) -> None:
    """Rebuild the construction-tree nodes of ``objects`` (best effort).

    FreeCAD's tree does not rebuild a branch when its children are created or
    removed underneath it (``mergeProject`` adds them, ``removeObject`` deletes
    them): the nodes then hang at the ROOT of the construction tree even though
    their parent is intact, which litters the root with a body's features.
    Expanding and collapsing the owning node makes the tree re-query its
    children. Without a GUI (``refresh_objects_trees`` is a no-op then) and on
    any failure the call is silently skipped — the tree is cosmetic and must
    never break a headless build.
    """
    if not objects:
        return
    try:
        refresh_objects_trees(list(objects))
    except Exception:  # noqa: BLE001 - a cosmetic refresh, never fatal.
        fc.Console.PrintWarning('could not refresh the construction tree\n')


def _restore_imported_view_state(
    objects: list[fc.DocumentObject],
) -> list[str]:
    """Show the ``Tip`` of every transferred/created body and rebuild its tree.

    A ``PartDesign::Body`` draws its geometry through its ``Tip`` (the last
    feature of the build chain). Both import paths — ``Document.mergeProject``
    used by ``move_objects_to_document`` and a GenCAD script run by
    ``create_objects_by_code`` — build the view providers from scratch, so a
    body can arrive with a HIDDEN tip: every data-level tool then reports the
    object as present while the 3D view and every snapshot show it EMPTY. That
    is the reason a freshly transferred part "is not visible in the document".

    The object itself is never shown here (a deliberately hidden original, such
    as the source of a robot link, must stay hidden); only the tip that makes a
    visible body draw its shape is restored. Grouped children are walked too, so
    a transferred ``App::Part`` is covered as well, and the tree nodes of the
    bodies/containers are refreshed so their features do not stay at the ROOT
    of the construction tree.

    Returns the names of the bodies whose tip was actually made visible; an
    already visible tip is left untouched and not reported.
    """
    members: list[fc.DocumentObject] = []
    for obj in objects:
        for member in _contained_objects(obj):
            if not any(member is item for item in members):
                members.append(member)

    fixed: list[str] = []
    for obj in members:
        if getattr(obj, 'TypeId', '') != 'PartDesign::Body':
            continue
        tip = getattr(obj, 'Tip', None)
        if tip is None:
            continue
        if _read_visibility(tip) is False:
            if _write_visibility(tip, True) is not None:
                fixed.append(_obj_name(obj))

    _refresh_trees_for([
        member for member in members
        if getattr(member, 'Group', None) or getattr(member, 'Tip', None)
    ])
    return fixed


def _object_info_impl(
    object_name: str,
    max_internal_geometry_items: int,
) -> dict[str, Any]:
    """Describe a single object (raw logic, runs on the main thread)."""
    obj = _resolve_object(object_name)
    info = _obj_basic_info(obj)
    info.update(_visibility_info(obj))
    # The composition of the object's Group (children in the tree).
    group = getattr(obj, 'Group', None)
    if group is not None:
        info['Group'] = [
            {
                'Name': o.Name,
                'Label': o.Label,
                'TypeId': o.TypeId,
            }
            for o in group
        ]
    if is_link(obj):
        info['Real'] = [r.Name for r in getattr(obj, 'Real', [])]
        info['Visual'] = [v.Name for v in getattr(obj, 'Visual', [])]
        info['Collision'] = [c.Name for c in getattr(obj, 'Collision', [])]
        info['MountedPlacement'] = _placement_to_dict(obj.MountedPlacement)
        # Mass is a Base.Quantity, convert to a JSON-serializable string.
        mass = getattr(obj, 'Mass', None)
        info['Mass'] = str(mass) if mass is not None else None
        info['MaterialCardName'] = getattr(obj, 'MaterialCardName', '')
        # Exact subelement-reference prefix for set_placement_between.
        reference = _reference_paths(obj)
        if reference:
            info['Reference'] = reference
    elif is_joint(obj):
        info['Parent'] = getattr(obj, 'Parent', '')
        info['Child'] = getattr(obj, 'Child', '')
        info['Type'] = getattr(obj, 'Type', '')
        info['Origin'] = _placement_to_dict(getattr(obj, 'Origin', fc.Placement()))
        # Limits are Base.Quantity, convert to JSON-serializable strings.
        lower = getattr(obj, 'LowerLimit', None)
        upper = getattr(obj, 'UpperLimit', None)
        info['LowerLimit'] = str(lower) if lower is not None else None
        info['UpperLimit'] = str(upper) if upper is not None else None
    health = _object_health(obj)
    if health is not None:
        info['Health'] = health
    info['Geometry'] = _object_geometry_info(obj, max_internal_geometry_items)
    return _round_floats(info)


def get_objects_info(
    object_labels: list[str],
    max_internal_geometry_items: int = 1000,
) -> dict[str, Any]:
    """Return detailed information for several objects in ONE call.

    ``object_labels`` lists object Labels (Name accepted as fallback). Each entry
    is described (basic info, ``Group``, and — for links/joints — Real/Visual/
    Collision/Mass/Reference or Parent/Child/limits, plus a ``Geometry`` entry
    with the global coordinates of every face and vertex). ALWAYS use this batch
    tool instead of looking up objects one by one.

    Returns ``{'status': 'ok', 'objects': {<name>: <info>, ...}}``. An
    unresolvable name does not abort the call: it is collected under ``errors``.
    """

    def _impl() -> dict[str, Any]:
        objects: dict[str, Any] = {}
        errors: dict[str, str] = {}
        for name in object_labels:
            try:
                objects[name] = _object_info_impl(name, max_internal_geometry_items)
            except Exception as exc:  # noqa: BLE001
                errors[name] = str(exc)
        result: dict[str, Any] = {'status': 'ok', 'objects': objects}
        if errors:
            result['errors'] = errors
        return result

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Visibility tool
# ---------------------------------------------------------------------------


def change_visibility(
    object_labels: list[str],
    visible: bool = True,
    include_tip: bool = True,
) -> dict[str, Any]:
    """Make objects (and the tip of their build chain) visible or hidden.

    A ``PartDesign::Body`` shows its geometry through the last feature of its
    chain — its ``Tip``. When that ``Tip`` is hidden the body looks EMPTY in the
    3D view and in a snapshot even though every other tool reports it as
    present, which is the usual reason a part "is not visible" on a picture.

    With ``visible=True`` (the default) each object is made visible and, when it
    has a ``Tip``, a hidden tip is made visible too — this is the fix for an
    invisible body. ``include_tip=False`` touches the object only. With
    ``visible=False`` both the object and its tip are hidden.

    Args:
        object_labels: Labels (preferred) or Names of the objects to change.
        visible: ``True`` to show, ``False`` to hide.
        include_tip: Also change the ``Tip`` of an object that has one.

    Returns:
        ``objects`` (one entry per object: previous/current ``visibility``, the
        ``tip`` name and its previous/current ``tip_visibility``, and whether
        anything was ``changed``), plus ``not_found`` and ``errors``.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        wanted = [str(item).strip() for item in (object_labels or []) if str(item).strip()]
        if not wanted:
            raise RuntimeError(
                'The "object_labels" argument must contain at least one object.',
            )
        objects: dict[str, Any] = {}
        not_found: list[str] = []
        errors: dict[str, str] = {}
        changed_any = False
        for name in wanted:
            try:
                obj = _resolve_object_in(doc, name)
            except RuntimeError as exc:
                not_found.append(name)
                errors[name] = str(exc)
                continue
            entry: dict[str, Any] = {
                'name': obj.Name,
                'label': getattr(obj, 'Label', ''),
                'type': obj.TypeId,
                'previous_visibility': _read_visibility(obj),
            }
            tip = getattr(obj, 'Tip', None)
            entry['tip'] = _obj_name(tip) if tip is not None else None
            entry['tip_previous_visibility'] = (
                _read_visibility(tip) if tip is not None else None
            )
            changed = False
            previous = _write_visibility(obj, visible)
            if previous is None:
                errors[name] = (
                    f'Object "{obj.Name}" has no view representation, so its '
                    'visibility cannot be changed.'
                )
            elif previous != bool(visible):
                changed = True
            if tip is not None and include_tip:
                tip_previous = _write_visibility(tip, visible)
                if tip_previous is not None and tip_previous != bool(visible):
                    changed = True
            entry['visibility'] = _read_visibility(obj)
            entry['tip_visibility'] = (
                _read_visibility(tip) if tip is not None else None
            )
            entry['changed'] = changed
            changed_any = changed_any or changed
            objects[obj.Name] = entry
        if changed_any:
            try:
                doc.recompute()
            except Exception:  # noqa: BLE001 - a redraw failure is not fatal.
                pass
            try:
                fcgui.update()
            except Exception:  # noqa: BLE001 - headless FreeCAD has no GUI.
                pass
        result: dict[str, Any] = {
            'status': 'ok',
            'document': doc.Name,
            'objects': objects,
        }
        if not_found:
            result['not_found'] = not_found
        if errors:
            result['errors'] = errors
        return result

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Document recompute (health check) tool
# ---------------------------------------------------------------------------

#: Console messages FreeCAD prints when a recompute leaves a broken feature.
_RECOMPUTE_ERROR_MARKERS: tuple[str, ...] = (
    'Wire is not closed.',
    'Link broken!',
)

#: Lower-case fragments that mark an otherwise unlabelled console line as a
#: recompute failure (a failing feature usually only prints its reason).
_RECOMPUTE_ERROR_FRAGMENTS: tuple[str, ...] = (
    'error',
    'exception',
    'traceback',
    'failed',
    'cannot',
    'not closed',
    'broken',
    'invalid',
    'no shape',
)


def _recompute_error_lines(text: str) -> list[str]:
    """Return the console lines of ``text`` that report a recompute failure."""
    found: list[str] = []
    seen: set[str] = set()
    for raw in (text or '').splitlines():
        line = raw.strip()
        if not line or line in seen:
            continue
        lowered = line.lower()
        if not any(
            marker.lower() in lowered for marker in _RECOMPUTE_ERROR_MARKERS
        ) and not any(
            fragment in lowered for fragment in _RECOMPUTE_ERROR_FRAGMENTS
        ):
            continue
        seen.add(line)
        found.append(line)
        if len(found) >= 200:
            break
    return found


def _recompute_problem_objects(doc: fc.Document) -> list[dict[str, Any]]:
    """Return the objects left with a failure state by the last recompute.

    A console message does not say WHICH object broke, so the state markers
    FreeCAD puts on the objects themselves are read too (``Invalid``/``Error``,
    including the ``Tip`` of a body). That list is what must be fixed or
    deleted and recreated.
    """
    problems: list[dict[str, Any]] = []
    for obj in _iter_document_objects(doc):
        state = _bad_state(obj)
        tip = getattr(obj, 'Tip', None)
        tip_state = _bad_state(tip) if tip is not None else []
        if not state and not tip_state:
            continue
        entry: dict[str, Any] = {
            'name': _obj_name(obj),
            'label': getattr(obj, 'Label', ''),
            'type': getattr(obj, 'TypeId', ''),
            'state': state,
        }
        if tip is not None:
            entry['tip'] = _obj_name(tip)
            entry['tip_state'] = tip_state
        health = _object_health(obj)
        if health is not None:
            entry['health'] = health
        problems.append(entry)
    return problems


def doc_recompute(document: str = '') -> dict[str, Any]:
    """Recompute the active document and report the errors it produces.

    The mandatory health check of the whole model: everything else (links,
    joints, collisions, mass, snapshots) silently works on missing geometry when
    a feature no longer recomputes. Run it after every build step and before
    declaring a robot finished.

    Two independent verdicts are returned, because a console message does not
    name its object and an object state does not carry the reason:

    - ``console_errors`` — the FreeCAD console lines produced by THIS
      recompute that report a failure (``Wire is not closed.``,
      ``Link broken!``, a traceback, ``Invalid``/``Error``, ...);
    - ``problem_objects`` — the objects FreeCAD left marked ``Invalid``/``Error``
      (their ``Tip`` included), each with its ``Health`` detail.

    A non-empty ``console_errors`` or ``problem_objects`` means the model must be
    repaired: fix the listed object or delete it and recreate it (``delete_objects``
    + the GenCAD code that built it, or ``modify_model``), never ignore the
    message and never rebuild the whole robot.

    Args:
        document: Document Name or Label; empty = the active document.

    Returns:
        ``status`` (``'ok'`` / ``'errors'``), ``document``, ``object_count``,
        ``console_errors``, ``problem_objects``, ``duration_ms`` and — when the
        recompute itself raised — ``error``.
    """
    started = time.monotonic()

    def _impl() -> dict[str, Any]:
        doc = _resolve_document(document)
        console_before = _console_text()
        raised = ''
        try:
            doc.recompute()
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            raised = f'{type(exc).__name__}: {exc}'
        QtGui.QApplication.processEvents()
        delta = _console_text()
        if delta.startswith(console_before):
            delta = delta[len(console_before):]
        console_errors = _recompute_error_lines(delta)
        problem_objects = _recompute_problem_objects(doc)
        status = 'errors' if (console_errors or problem_objects or raised) else 'ok'
        result: dict[str, Any] = {
            'status': status,
            'document': doc.Name,
            'object_count': len(list(_iter_document_objects(doc))),
            'console_errors': console_errors,
            'problem_objects': problem_objects,
            'duration_ms': round((time.monotonic() - started) * 1000.0, 1),
        }
        if raised:
            result['error'] = raised
        return result

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Overlap-check tool
# ---------------------------------------------------------------------------


def check_overlap(
    parent: str,
    child: str,
    tolerance: float = _OVERLAP_LINEAR_TOL,
) -> dict[str, Any]:
    """Test whether two objects/links overlap in space (the mandatory check).

    The decision is the boolean intersection volume of the two solids, computed
    by FreeCAD: read the returned ``overlap`` boolean, never assume the values. A
    shared face (parts merely touching) is NOT an overlap. ``parent``/``child``
    are object/link names or Labels (a ``Cross::Link`` contributes its ``Real``
    geometry). Also returns the per-axis AABB intervals (``axes.x/y/z``) and
    ``min_distance``.
    """

    def _impl() -> dict[str, Any]:
        parent_obj = _resolve_object(parent)
        child_obj = _resolve_object(child)
        result = _overlap_between(parent_obj, child_obj, tolerance)
        result['status'] = 'overlap' if result['overlap'] else 'ok'
        return _round_floats(result)

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Measurement tool
# ---------------------------------------------------------------------------


def _subelement_kind(name: str) -> str:
    """Return ``'Face'``, ``'Edge'`` or ``'Vertex'`` for a subelement name.

    ``name`` may be a BARE token (``Face2``) or a FULL subelement path
    (``wheel001.Cylinder.Face2``) — only the last segment carries the
    ``Face``/``Edge``/``Vertex`` token, the leading segments are the inner
    link/feature levels.
    """
    last = name.rsplit('.', 1)[-1] if name else ''
    for kind in ('Face', 'Edge', 'Vertex'):
        if last.startswith(kind) and last[len(kind):].isdigit():
            return kind
    return ''


def _shape_kind(shape: Any) -> str:
    """Return ``'Face'``, ``'Edge'`` or ``'Vertex'`` from the shape itself.

    Used as a fallback when the subelement name carries no kind token, so a
    circular face/edge is still recognised as such.
    """
    shape_type = getattr(shape, 'ShapeType', '')
    return shape_type if shape_type in ('Face', 'Edge', 'Vertex') else ''


def _placed_subelement_shape(shape_obj: fc.DocumentObject, shape: Any) -> Any:
    """Return ``shape`` transformed to GLOBAL coordinates.

    A subelement read from the selection is in the object's own coordinate
    system (already placed by the object's ``Placement``); the ancestor
    transform maps it to global coordinates — the same convention as
    ``_placed_shape_and_ranges``. It is the identity for the ``Real`` element
    of a robot link, whose shape is already global.
    """
    ancestor = _ancestor_placement(shape_obj)
    if ancestor.isIdentity():
        return shape
    try:
        placed = shape.copy()
        placed.transformShape(ancestor.Matrix)
        return placed
    except Exception:  # noqa: BLE001
        return shape


def _subelement_hint(doc: fc.Document, ref: str) -> str:
    """Return a hint naming the valid subelement paths for a bare ``ref``.

    ``ref`` is an object name without a subelement (a robot link ``l_...``,
    its Real element ``real_l_...`` or any other object). The hint is built
    from the object tree so the agent gets the exact
    ``<real_link>.<inner_link_name>.<feature>.<subelement>`` prefix instead of
    guessing it.
    """
    try:
        obj = _resolve_object(ref)
    except RuntimeError:
        return ''
    link_obj: Optional[fc.DocumentObject] = None
    if is_link(obj):
        link_obj = obj
    else:
        link_obj, _real_link = _find_link_by_real_tree(doc, obj.Name)
    if link_obj is None:
        return ''
    paths = _reference_paths(link_obj)
    if not paths:
        return ''
    return (
        f'Use a subelement of the Real element of link "{link_obj.Name}", '
        f'e.g. "{paths["example"]}" (prefix "{paths["prefix"]}").'
    )


def _measure_reference(doc: fc.Document, ref: str) -> dict[str, Any]:
    """Resolve a measurement reference to geometry in GLOBAL coordinates.

    A reference MUST be a full subelement path
    ``<real_link>.<inner_link_name>.<feature>.<subelement>`` — the same format
    as ``set_placement_between`` (tolerant to Name/Label mixups and missing
    levels) — or an LCS (its origin is the measured point).

    A bare object name (a robot link ``l_...``, its Real element
    ``real_l_...`` or any other whole object) is REJECTED: such an object has
    no geometry of its own (an ``App::Link`` has an empty ``Shape``), so a
    measurement on it would be meaningless. The error names the exact
    subelement prefix to use instead.
    """
    obj: Optional[fc.DocumentObject] = None
    try:
        obj = _resolve_object(ref)
    except RuntimeError:
        obj = None
    if obj is not None:
        if is_lcs(obj):
            # The LCS origin in GLOBAL coordinates (an LCS may live inside a
            # body, so its own Placement is not enough).
            point = obj.Placement.Base
            if hasattr(obj, 'getGlobalPlacement'):
                try:
                    point = obj.getGlobalPlacement().Base
                except Exception:  # noqa: BLE001
                    pass
            return {
                'object': obj.Name,
                'subelement': '',
                'kind': 'LCS',
                'shape': None,
                'point': point,
            }
        hint = _subelement_hint(doc, ref)
        raise RuntimeError(
            f'"{ref}" is a whole object, not a subelement. measure_geometry '
            'accepts ONLY a full subelement path '
            '"<real_link>.<inner_link_name>.<feature>.<subelement>" (e.g. '
            '"real_l_wheel001_.wheel001.Cylinder.Face2") or an LCS. '
            + (hint or 'Call get_objects_info(...) to get the exact path.')
        )
    # A subelement path: reuse the tolerant resolver of the placement tools.
    info = _select_link_subelement(doc, ref)
    shape = None
    shape_obj = None
    try:
        for entry in fcgui.Selection.getSelectionEx(doc.Name, 0):
            if entry.ObjectName != info['object']:
                continue
            subs = list(getattr(entry, 'SubObjects', []) or [])
            names = list(getattr(entry, 'SubElementNames', []) or [])
            for name, sub in zip(names, subs):
                if name == info['subelement']:
                    shape = sub
                    shape_obj = entry.Object
                    break
            if shape is None and subs:
                # The subelement name may be reported with a different prefix
                # (e.g. through the App::Link); the single selected sub-shape
                # is still the one that was resolved.
                shape = subs[0]
                shape_obj = entry.Object
            if shape is not None:
                break
    finally:
        fcgui.Selection.clearSelection()
    if shape is None or shape_obj is None:
        raise RuntimeError(
            f'Cannot read the geometry of "{ref}" (resolved to '
            f'"{info["object"]}.{info["subelement"]}").',
        )
    placed = _placed_subelement_shape(shape_obj, shape)
    # ``info['subelement']`` is a FULL path (``wheel001.Cylinder.Face2``), so
    # the kind must be read from its last segment; the shape itself is the
    # fallback when the path carries no ``Face``/``Edge``/``Vertex`` token
    # (e.g. a geometric element selected through an App::Link).
    kind = (
        _subelement_kind(info['subelement'])
        or _shape_kind(shape)
        or _shape_kind(placed)
    )
    return {
        'object': info['object'],
        'subelement': info['subelement'],
        'kind': kind,
        # ``shape`` is GLOBAL (used for distances); ``raw_shape`` stays in the
        # object's own system so a cylinder/circle keeps its true type (a
        # general transform may turn it into a B-spline and lose the radius).
        'shape': placed,
        'raw_shape': shape,
        'placement': _ancestor_placement(shape_obj),
        'point': None,
    }


def _measure_point(geom: dict[str, Any]) -> Optional[fc.Vector]:
    """Return the representative point of a measurement reference."""
    if geom['kind'] == 'LCS':
        return geom['point']
    shape = geom['shape']
    if shape is None:
        return None
    if geom['kind'] == 'Vertex':
        return shape.Point
    try:
        return shape.CenterOfMass
    except Exception:  # noqa: BLE001
        return None


def _geometry_type(geometry: Any) -> str:
    """Return the OCC type name of a curve/surface (``Circle``, ``Cylinder``...).

    The class name is used first; ``Part.ArcOfCircle`` (a trimmed circle) and
    friends are reported as their base type. ``isDerivedFrom`` is the fallback
    for subclasses, so a circular edge is recognised whatever the concrete
    Python class is.
    """
    if geometry is None:
        return ''
    name = geometry.__class__.__name__
    if name.startswith('ArcOf'):
        name = name[len('ArcOf'):]
    for candidate, fc_type in (
        ('Circle', 'Part::GeomCircle'),
        ('Cylinder', 'Part::GeomCylinder'),
        ('Sphere', 'Part::GeomSphere'),
        ('Torus', 'Part::GeomToroid'),
        ('Cone', 'Part::GeomCone'),
        ('Plane', 'Part::GeomPlane'),
    ):
        if name == candidate:
            return candidate
        try:
            if geometry.isDerivedFrom(fc_type):
                return candidate
        except Exception:  # noqa: BLE001
            pass
    return name


def _circular_parameters(
    shape: Any, kind: str, placement: Optional[fc.Placement] = None,
) -> dict[str, Any]:
    """Return radius/diameter/center/axis when the geometry is circular.

    ``kind`` is ``'Face'``, ``'Edge'`` or ``'Vertex'`` — a whole object is
    never measured (``measure_geometry`` requires a subelement path). The kind
    may be empty (the subelement path carries no ``Face``/``Edge`` token), in
    which case the shape itself decides.

    ``shape`` MUST be the shape in the OBJECT's own coordinate system (not the
    globally placed copy), because a general transform (``transformShape``)
    may convert a ``Cylinder``/``Circle`` into a B-spline and hide its radius.
    ``placement`` (the ancestor transform) is applied to the returned
    ``center``/``axis`` only.
    """
    result: dict[str, Any] = {}
    if kind not in ('Face', 'Edge'):
        kind = _shape_kind(shape)
    placement = placement or fc.Placement()

    def _center(vector: Any) -> list[float]:
        return _vector_to_list(placement.multVec(vector))

    def _axis(vector: Any) -> list[float]:
        return _vector_to_list(placement.Rotation.multVec(vector))

    if kind == 'Edge':
        curve = getattr(shape, 'Curve', None)
        if _geometry_type(curve) == 'Circle':
            result['radius'] = curve.Radius
            result['diameter'] = 2.0 * curve.Radius
            result['center'] = _center(curve.Center)
            result['axis'] = _axis(curve.Axis)
            result['circular'] = True
        return result
    if kind != 'Face':
        return result
    surface = getattr(shape, 'Surface', None)
    surface_type = _geometry_type(surface)
    if surface_type == 'Cylinder':
        result['radius'] = surface.Radius
        result['diameter'] = 2.0 * surface.Radius
        result['center'] = _center(surface.Center)
        result['axis'] = _axis(surface.Axis)
        result['circular'] = True
    elif surface_type == 'Sphere':
        result['radius'] = surface.Radius
        result['diameter'] = 2.0 * surface.Radius
        result['center'] = _center(surface.Center)
        result['circular'] = True
    elif surface_type == 'Torus':
        result['major_radius'] = surface.MajorRadius
        result['minor_radius'] = surface.MinorRadius
        result['center'] = _center(surface.Center)
        result['axis'] = _axis(surface.Axis)
        result['circular'] = True
    elif surface_type == 'Cone':
        result['radius'] = surface.Radius
        result['diameter'] = 2.0 * surface.Radius
        result['semi_angle'] = surface.SemiAngle
        result['axis'] = _axis(surface.Axis)
        result['circular'] = True
    elif surface_type == 'Plane':
        # A planar DISC (e.g. the flat end of a cylinder): its OUTER wire is
        # circular. The wire may be split into several circular arcs, so every
        # circular edge is considered and the one with the LARGEST radius wins
        # (the outer boundary, not a coaxial hole).
        outer = getattr(shape, 'OuterWire', None)
        best = None
        for edge in list(getattr(outer, 'Edges', []) or []):
            curve = getattr(edge, 'Curve', None)
            if _geometry_type(curve) == 'Circle' and getattr(curve, 'Radius', 0) > 0:
                if best is None or curve.Radius > best.Radius:
                    best = curve
        if best is not None:
            result['radius'] = best.Radius
            result['diameter'] = 2.0 * best.Radius
            result['center'] = _center(best.Center)
            result['axis'] = _axis(best.Axis)
            result['circular'] = True
    return result


def _measure_summary(geom: dict[str, Any]) -> dict[str, Any]:
    """Return a compact description of a measurement reference."""
    summary: dict[str, Any] = {
        'object': geom['object'],
        'subelement': geom['subelement'],
        'kind': geom['kind'],
    }
    if geom['kind'] == 'LCS':
        summary['point'] = _vector_to_list(geom['point'])
        return summary
    shape = geom['shape']
    if shape is None:
        return summary
    if geom['kind'] == 'Vertex':
        summary['point'] = _vector_to_list(shape.Point)
        return summary
    point = _measure_point(geom)
    if point is not None:
        summary['center'] = _vector_to_list(point)
    if geom['kind'] == 'Edge':
        try:
            summary['length'] = shape.Length
        except Exception:  # noqa: BLE001
            pass
    elif geom['kind'] == 'Face':
        try:
            summary['area'] = shape.Area
        except Exception:  # noqa: BLE001
            pass
    raw_shape = geom.get('raw_shape', shape)
    # The exact geometric type (``Circle``, ``Cylinder``, ``Plane``...), so a
    # non-circular result is self-explanatory.
    if geom['kind'] == 'Edge':
        curve_type = _geometry_type(getattr(raw_shape, 'Curve', None))
        if curve_type:
            summary['curve_type'] = curve_type
    elif geom['kind'] == 'Face':
        surface_type = _geometry_type(getattr(raw_shape, 'Surface', None))
        if surface_type:
            summary['surface_type'] = surface_type
    summary.update(
        _circular_parameters(
            raw_shape,
            geom['kind'],
            geom.get('placement'),
        ),
    )
    return summary


def measure_geometry(
    ref1: str,
    ref2: str = '',
    mode: str = 'auto',
) -> dict[str, Any]:
    """Measure a distance between two subelements or the radius of one.

    ``ref1``/``ref2`` must be FULL subelement paths in the
    ``set_placement_between`` format
    (``<real_link>.<inner_link_name>.<feature>.<subelement>``) or an LCS; a bare
    object name is REJECTED with a hint naming the exact prefix. All values are
    in **millimetres**.

    - ``ref2`` given (``distance``): ``distance`` = the real minimum gap,
      ``center_distance`` and the per-axis ``delta`` of the centers.
    - ``ref2`` omitted (``radius``): ``radius``/``diameter``/``center``/``axis``
      of a circular edge, a cylindrical/spherical/toroidal/conical face or a
      planar disc; ``circular`` tells whether one was found.

    Use it for EVERY value that must be exact (gaps, wheel separation, radii,
    offsets) instead of estimating from bounding boxes.
    """
    if mode not in ('auto', 'distance', 'radius'):
        raise RuntimeError(
            f'Unknown mode "{mode}". Use "auto" (default), "distance" or '
            '"radius".',
        )
    if mode == 'distance' and not ref2:
        raise RuntimeError('mode="distance" requires ref2.')
    if mode == 'radius' and ref2:
        raise RuntimeError(
            'mode="radius" measures ref1 only; omit ref2 (or use '
            'mode="distance").',
        )

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        geom1 = _measure_reference(doc, ref1)
        summary1 = _measure_summary(geom1)
        if not ref2:
            result: dict[str, Any] = {
                'status': 'ok',
                'mode': 'radius',
                'ref1': summary1,
                'units': 'mm',
            }
            for key in (
                'radius', 'diameter', 'major_radius', 'minor_radius',
                'center', 'axis', 'circular',
            ):
                if key in summary1:
                    result[key] = summary1[key]
            if not result.get('circular'):
                result['circular'] = False
                result['note'] = (
                    'The reference is not circular: its geometry is a '
                    f'{summary1.get("kind") or "subelement"} of type '
                    f'"{summary1.get("surface_type") or summary1.get("curve_type") or "unknown"}" '
                    'carrying no radius. Pass a circular edge (a rim or a '
                    'hole) or a cylindrical/spherical/toroidal/conical face '
                    '(or a planar disc, the flat end of a cylinder), or give '
                    'ref2 to measure a distance.'
                )
            return _round_floats(result)
        geom2 = _measure_reference(doc, ref2)
        summary2 = _measure_summary(geom2)
        shape1 = geom1['shape']
        shape2 = geom2['shape']
        distance: Optional[float] = None
        closest: dict[str, Any] = {}
        if shape1 is not None and shape2 is not None:
            try:
                dist, points, _info = shape1.distToShape(shape2)
                distance = dist
                if len(points) >= 2:
                    closest = {
                        'ref1': _vector_to_list(points[0]),
                        'ref2': _vector_to_list(points[1]),
                    }
            except Exception:  # noqa: BLE001
                distance = None
        point1 = _measure_point(geom1)
        point2 = _measure_point(geom2)
        center_distance: Optional[float] = None
        delta: Optional[dict[str, float]] = None
        if point1 is not None and point2 is not None:
            center_distance = (point2 - point1).Length
            delta = {
                'x': point2.x - point1.x,
                'y': point2.y - point1.y,
                'z': point2.z - point1.z,
            }
        if distance is None:
            # Fall back to the distance between the reference points.
            if point1 is None or point2 is None:
                raise RuntimeError(
                    f'Cannot measure the distance between "{ref1}" and '
                    f'"{ref2}": at least one reference has no geometry. '
                    'Pass a full subelement path '
                    '"<real_link>.<inner_link_name>.<feature>.<subelement>" '
                    '(e.g. "real_l_wheel001_.wheel001.Cylinder.Face2") or an '
                    'LCS.',
                )
            distance = center_distance
            closest = {
                'ref1': _vector_to_list(point1),
                'ref2': _vector_to_list(point2),
            }
        return _round_floats({
            'status': 'ok',
            'mode': 'distance',
            'ref1': summary1,
            'ref2': summary2,
            'distance': distance,
            'center_distance': center_distance,
            'delta': delta,
            'closest_points': closest,
            'units': 'mm',
        })

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# Snapshot tool
# ---------------------------------------------------------------------------


def _add_joint_axis_labels(
        obj: fc.DocumentObject,
        rotation: Any = None,
        view_direction: Optional[fc.Vector] = None,
) -> list[tuple[Any, Any]]:
    """Annotate the joint's axes with ``X``/``Y``/``Z`` labels.

    The labels are added to the joint's markers node (the same node the axis
    arrows are drawn into), so they inherit the joint's visibility and the
    selection highlight, matching the arrow they annotate.

    The label height is proportional to the joint's size, taken as its
    ``AxisLength`` (the length of the Z arrow). Each label sits near the tip of
    its arrow, pushed sideways off the axis so the letter does not overlap the
    arrow itself.

    ``rotation`` is the orientation of the text plane (a ``FreeCAD.Rotation``
    or an ``SbRotation``). Pass the camera's orientation so the letters face
    the viewer and stay upright instead of being tilted.

    ``view_direction`` is the camera's view direction. It is used for the
    sideways offset: the label is moved along the direction perpendicular to
    both the axis and the view direction, which lies in the image plane, so the
    letter appears beside the arrow on screen.

    Return the list of ``(parent_node, label_node)`` pairs so the caller can
    remove the labels again (see ``_remove_joint_axis_labels``).
    """
    from ..coin_utils import text_3d

    vobj = getattr(obj, 'ViewObject', None)
    if vobj is None:
        return []
    # No arrows are drawn (and no labels are needed) when the axes are hidden.
    if not (getattr(vobj, 'Visibility', False) and getattr(vobj, 'ShowAxis', False)):
        return []
    axis_length = getattr(vobj, 'AxisLength', None)
    length = axis_length.Value if axis_length is not None else 0.0
    if not length:
        return []
    placement = getattr(obj, 'Placement', None)
    if placement is None:
        return []
    # Matches the arrow style used in ``joint_proxy._ViewProviderJoint.draw``.
    if getattr(obj, 'Type', '') == 'fixed':
        z_color = (0.0, 0.0, 0.7)
    else:
        z_color = (0.0, 0.0, 1.0)
    # The label height is proportional to the joint's size (its axis length).
    size = length * 0.12
    # The text is centered on its position, so pull it back by half its height
    # (plus a small margin) to keep the whole letter INSIDE the axis extent.
    inset = size * 0.6
    # Push the label sideways off the arrow: the letter is placed on a line
    # parallel to the axis, offset by just over its own half-size, so it clears
    # the shaft and the cone while staying close to the axis.
    side_offset = size * 0.85
    # (label, local axis direction, local position, color)
    axes = (
        ('Z', fc.Vector(0.0, 0.0, 1.0),
         fc.Vector(0.0, 0.0, length - inset), z_color),
        ('X', fc.Vector(1.0, 0.0, 0.0),
         fc.Vector(length / 2.0 - inset, 0.0, 0.0), (1.0, 0.0, 0.0)),
        ('Y', fc.Vector(0.0, 1.0, 0.0),
         fc.Vector(0.0, length / 2.0 - inset, 0.0), (0.0, 1.0, 0.0)),
    )
    # Draw into the markers node (the arrows' node) when available, so the
    # labels follow the standard visibility toggle; fall back to the root node.
    proxy = getattr(vobj, 'Proxy', None)
    parent = getattr(proxy, '_markers', None)
    if parent is None:
        parent = getattr(vobj, 'RootNode', None)
    if parent is None:
        return []
    added: list[tuple[Any, Any]] = []
    for label, local_direction, local_position, color in axes:
        position = placement * local_position
        if view_direction is not None and view_direction.Length > 0.0:
            # Offset the label in the image plane, perpendicular to the arrow as
            # seen on screen: the cross product of the axis and the view
            # direction is perpendicular to both, so the letter ends up beside
            # the arrow instead of on top of it.
            axis_world = placement.Rotation.multVec(local_direction)
            side = axis_world.cross(view_direction)
            if side.Length > 0.0:
                side.normalize()
                position = position + side * side_offset
        node = text_3d(
            label,
            position=position,
            color=color,
            size=size,
            rotation=rotation,
        )
        parent.addChild(node)
        added.append((parent, node))
    return added


def _remove_joint_axis_labels(added: list[tuple[Any, Any]]) -> None:
    """Remove the label nodes added by ``_add_joint_axis_labels``."""
    for parent, node in added:
        try:
            parent.removeChild(node)
        except Exception:  # noqa: BLE001
            pass


#: Cross types whose only 3D representation is the sensor field-of-view
#: visualization (a camera frustum, a lidar sector, a set of ultrasound rays).
_SENSOR_FOV_TYPES = (
    'Cross::Sensor',
    'Cross::SensorLink',
    'Cross::SensorJoint',
)


def _is_sensor_object(obj: fc.DocumentObject) -> bool:
    """Return True for objects that only draw a sensor field of view."""
    return any(has_cross_type(obj, type_name) for type_name in _SENSOR_FOV_TYPES)


def _iter_document_objects(doc: fc.Document) -> Iterator[fc.DocumentObject]:
    """Yield every object of ``doc``, including the nested ones.

    ``doc.Objects`` lists only the top-level objects, while a sensor is added
    to the ``Group`` of its parent link, joint or robot. The groups are walked
    recursively so the nested objects are seen too.
    """
    seen: set[int] = set()
    stack = list(doc.Objects)
    while stack:
        obj = stack.pop()
        if id(obj) in seen:
            continue
        seen.add(id(obj))
        yield obj
        stack.extend(list(getattr(obj, 'Group', []) or []))


def _hide_sensor_fovs(doc: fc.Document) -> dict[str, bool]:
    """Hide the field-of-view visualization of the sensors in ``doc``.

    The field of view (a camera frustum or a lidar sector of a
    ``Cross::Sensor``) is the ONLY 3D content of a sensor object and it
    follows the object's standard ``Visibility`` property: the sensor draws
    it into a registered display-mode node (see ``_ViewProviderSensor``).
    Hiding the object therefore hides exactly the zone (the view provider
    clears or redraws the content on the visibility change).

    A snapshot needs that because the zones are large translucent volumes:
    they cover the parts being positioned and the joint axes being inspected.

    Return the ``{name: True}`` of the objects that were visible and have just
    been hidden, so the caller can restore them (see
    ``_restore_view_visibilities``). Sensors that were already hidden are not
    touched and therefore not returned.
    """
    saved: dict[str, bool] = {}
    for obj in _iter_document_objects(doc):
        if not _is_sensor_object(obj):
            continue
        vobj = getattr(obj, 'ViewObject', None)
        if vobj is None or not getattr(vobj, 'Visibility', False):
            continue
        saved[obj.Name] = True
        vobj.Visibility = False
    return saved


def _restore_view_visibilities(
    doc: fc.Document,
    saved: dict[str, bool],
) -> None:
    """Restore view-object visibilities saved before modifying them.

    ``saved`` maps an object name to its visibility before the snapshot (see
    ``_hide_sensor_fovs`` and the joint hiding in ``get_snapshot``). Objects
    that no longer exist or already have the wanted state are skipped, so a
    redundant visibility change (and the redraw it triggers) is avoided.
    """
    for name, visible in saved.items():
        obj = doc.getObject(name)
        vobj = getattr(obj, 'ViewObject', None) if obj is not None else None
        if vobj is None or bool(getattr(vobj, 'Visibility', False)) == visible:
            continue
        vobj.Visibility = visible


def _is_blank_image(path: str) -> bool:
    """Return ``True`` when the saved image is a single flat color.

    Right after FreeCAD starts (or after the 3D view was just modified) the
    first ``saveImage()`` can return an all-white frame because the view has
    not been rendered yet. Such a frame carries no information, so the caller
    retries instead of returning a useless white picture.
    """
    image = QtGui.QImage(path)
    if image.isNull():
        return True
    width = image.width()
    height = image.height()
    if not (width and height):
        return True
    # Sample a coarse grid instead of every pixel: a rendered view always has
    # some variation, a blank one is uniform.
    first = image.pixelColor(0, 0)
    for x in range(0, width, max(1, width // 16)):
        for y in range(0, height, max(1, height // 16)):
            if image.pixelColor(x, y) != first:
                return False
    return True


def _snapshot_content_blocks(
    width: int,
    height: int,
    format: str,
    data: bytes,
    view_name: str = 'isometric',
) -> list[Any]:
    """Build the MCP content blocks for a captured 3D view.

    A plain ``dict`` return value is JSON-dumped by the MCP SDK into a single
    *text* block (``_convert_to_content``), so a base64 ``data:`` URI would
    reach the agent as text - truncated when large - instead of as an image.
    Returning real content blocks (a ``TextContent`` line with the image size
    plus an ``ImageContent`` carrying the pixels) is what a vision agent can
    actually look at.

    The ``mcp`` SDK is imported on demand: it is a lazily pip-installed
    dependency, so it must not be required at module import time.
    """
    from mcp.types import ImageContent, TextContent

    mime = 'image/png' if format == 'png' else f'image/{format}'
    return [
        TextContent(
            type='text',
            text=(
                f'3D view snapshot ({view_name}): '
                f'{width}x{height} {format} ({mime}).'
            ),
        ),
        ImageContent(
            type='image',
            data=base64.b64encode(data).decode('ascii'),
            mime_type=mime,
        ),
    ]


#: Camera orientations accepted by ``get_snapshot``'s ``view`` argument, in the
#: order they are reported in error messages. Each one is applied by calling the
#: matching ``View3DInventorPy`` method (``view.viewIsometric()``, ...), see
#: ``_apply_view_orientation``.
_VIEW_ORIENTATIONS: tuple[str, ...] = (
    'isometric',
    'axonometric',
    'top',
    'bottom',
    'front',
    'rear',
    'left',
    'right',
)

#: Aliases accepted for the ``view`` argument (``iso`` is what agents type).
_VIEW_ALIASES: dict[str, str] = {
    'iso': 'isometric',
    'axo': 'axonometric',
    'back': 'rear',
    'side': 'right',
    'default': 'isometric',
}


def _normalize_view_name(view: str) -> str:
    """Return the canonical orientation name for ``view``.

    An unknown name raises a ``ValueError`` listing the accepted ones, so a typo
    reaches the agent as an actionable message instead of silently producing an
    isometric snapshot.
    """
    key = (view or 'isometric').strip().lower()
    key = _VIEW_ALIASES.get(key, key)
    if key not in _VIEW_ORIENTATIONS:
        raise ValueError(
            f'Unknown snapshot view "{view}". Accepted: '
            + ', '.join(_VIEW_ORIENTATIONS)
            + ' (aliases: ' + ', '.join(_VIEW_ALIASES) + ').',
        )
    return key


def _apply_view_orientation(view: Any, name: str) -> None:
    """Turn the 3D view camera to the orientation ``name``.

    ``view`` is the ``View3DInventorPy`` of the document's active 3D view; each
    orientation calls the corresponding ``view.viewXxx()`` method directly.

    Only the camera orientation changes. ``get_snapshot`` calls it AFTER the
    focus/fit — one second after it, so the 3D view has finished applying the
    selection — and the fit's distance and target are kept, so a top/front/...
    view shows the same region as the isometric one, just from that side.
    """
    if name == 'isometric':
        view.viewIsometric()
    elif name == 'axonometric':
        view.viewAxonometric()
    elif name == 'top':
        view.viewTop()
    elif name == 'bottom':
        view.viewBottom()
    elif name == 'front':
        view.viewFront()
    elif name == 'rear':
        view.viewRear()
    elif name == 'left':
        view.viewLeft()
    elif name == 'right':
        view.viewRight()
    else:  # pragma: no cover - ``view`` is validated beforehand.
        raise ValueError(f'Unknown snapshot view "{name}".')


def _resolve_focus_object(name: str) -> fc.DocumentObject:
    """Resolve the snapshot target by Label first, then by Name.

    Labels are what the agent knows (it reads them from the model tree and from
    the plan), while Names carry FreeCAD's numeric suffixes. Resolving Label
    first therefore matches the agent's mental model; the Name is only used when
    no Label matches (a Label may be edited by the user, a Name is stable).
    An ambiguous Label raises with the candidate Names so the agent can pass a
    Name instead.
    """
    doc = _active_doc()
    wanted = (name or '').strip()
    if not wanted:
        raise RuntimeError('The snapshot focus object must not be empty.')
    by_label = doc.getObjectsByLabel(wanted)
    if len(by_label) == 1:
        return by_label[0]
    if len(by_label) > 1:
        candidates = ', '.join(obj.Name for obj in by_label)
        raise RuntimeError(
            f'Ambiguous Label "{wanted}". Candidates: {candidates}. '
            'Pass the Name instead.',
        )
    obj = doc.getObject(wanted)
    if obj is None:
        raise RuntimeError(
            f'Object "{wanted}" not found in document "{doc.Name}" '
            '(tried Label and Name).',
        )
    return obj


def _keep_visible_tree(target: fc.DocumentObject) -> set[str]:
    """Return the Names that must stay visible together with ``target``.

    Hiding "everything but the part" must not break a part that is a container:
    an ``Std_Part``/``Cross::Link`` has its geometry in children, so the whole
    subtree below the target stays visible, and so do the parents that carry its
    placement. Only the unrelated objects are hidden.
    """
    keep: set[str] = set()
    # Descendants (Group / Link structure) of the target.
    stack = [target]
    while stack:
        obj = stack.pop()
        name = getattr(obj, 'Name', '')
        if not name or name in keep:
            continue
        keep.add(name)
        stack.extend(list(getattr(obj, 'Group', []) or []))
        stack.extend(list(getattr(obj, 'OutList', []) or []))
    # Ancestors: a parent's visibility can drive the child's on screen.
    stack = [target]
    seen: set[int] = set()
    while stack:
        obj = stack.pop()
        if id(obj) in seen:
            continue
        seen.add(id(obj))
        for parent in list(getattr(obj, 'InList', []) or []):
            parent_name = getattr(parent, 'Name', '')
            if parent_name:
                keep.add(parent_name)
            stack.append(parent)
    return keep


def _isolate_object(
    doc: fc.Document,
    target: fc.DocumentObject,
) -> dict[str, bool]:
    """Hide every object unrelated to ``target`` and return the saved state.

    The returned ``{name: visible_before}`` mapping is fed to
    ``_restore_view_visibilities`` so the document looks exactly as before the
    snapshot, whether the capture succeeded or not. The target, its subtree and
    its ancestors keep their current visibility. The ``Tip`` of the target is
    made visible when it is hidden: a hidden tip shows nothing of the part, so
    isolating a body would otherwise frame an empty region.
    """
    tip = getattr(target, 'Tip', None)
    if tip is not None:
        _write_visibility(tip, True)
    keep = _keep_visible_tree(target)
    saved: dict[str, bool] = {}
    for obj in _iter_document_objects(doc):
        if obj.Name in keep:
            continue
        vobj = getattr(obj, 'ViewObject', None)
        if vobj is None or not getattr(vobj, 'Visibility', False):
            continue
        saved[obj.Name] = True
        vobj.Visibility = False
    return saved


#: Minimum and maximum gap (mm) between the object surface and the camera when a
#: sub-element is framed: 3 cm by default and never more than 10 cm.
_SUBELEMENT_FOCUS_GAP_MM = 30.0
_SUBELEMENT_FOCUS_GAP_MAX_MM = 100.0


def _subelement_focus_object(
    doc: fc.Document,
    subelement: str,
) -> tuple[fc.DocumentObject, Any]:
    """Resolve a sub-element path to ``(focus_object, global_point)``.

    ``subelement`` is the same path the measuring and positioning tools take
    (``<real_link>.<inner_link_name>.<feature>.<subelement>``) or an LCS name.
    The returned object is the robot link owning the geometry (so the whole link
    can be isolated and framed) and the point is the element's representative
    point in GLOBAL coordinates (a face/edge centre-of-mass, a vertex point, an
    LCS origin) — the point the camera must look at.
    """
    geom = _measure_reference(doc, subelement)
    point = _measure_point(geom)
    if point is None:
        raise RuntimeError(
            f'Cannot read the position of the sub-element "{subelement}".',
        )
    focus: Optional[fc.DocumentObject] = None
    owner = doc.getObject(geom['object'])
    if owner is not None and is_link(owner):
        focus = owner
    else:
        link_obj, real_link = _find_link_by_real_tree(doc, geom['object'])
        focus = link_obj or real_link
    if focus is None:
        focus = owner
    if focus is None:
        raise RuntimeError(
            f'Cannot find the object that owns the sub-element "{subelement}".',
        )
    return focus, point


def _aabb_exit_distance(
    point: Any,
    direction: Any,
    ranges: dict[str, list[float]],
) -> float:
    """Return how far ``point`` must travel along ``direction`` to leave the box."""
    crossings: list[float] = []
    for axis in ('x', 'y', 'z'):
        component = getattr(direction, axis)
        low, high = ranges[axis]
        origin = getattr(point, axis)
        if component > 1e-9:
            crossings.append((high - origin) / component)
        elif component < -1e-9:
            crossings.append((low - origin) / component)
    positive = [value for value in crossings if value > 0.0]
    return min(positive) if positive else 0.0


def _focus_camera_on_subelement(
    view3d: Any,
    focus_obj: fc.DocumentObject,
    point: Any,
    gap_mm: float,
) -> bool:
    """Place the camera just outside ``focus_obj``, aimed at ``point``.

    Fitting the view to a link always frames the WHOLE link, so a face, edge or
    vertex is far too small to inspect. The camera is therefore moved along the
    current view direction (the side-argument of ``get_snapshot`` keeps working)
    until it sits ``gap_mm`` away from the surface of the object's bounding box:
    it never enters the object's contour, and the gap stays between 3 cm and
    10 cm. The camera then looks straight at the sub-element.

    Returns ``True`` when the camera was moved.
    """
    _shape, ranges = _placed_shape_and_ranges(focus_obj)
    if not ranges:
        return False
    try:
        view_direction = view3d.getViewDirection()
    except Exception:  # noqa: BLE001 - API may differ.
        return False
    # ``getViewDirection`` points from the camera towards the scene, so the
    # outward direction (point -> camera) is its opposite.
    direction = fc.Vector(
        -view_direction.x, -view_direction.y, -view_direction.z,
    )
    if direction.Length < 1e-9:
        return False
    direction.normalize()
    exit_distance = _aabb_exit_distance(point, direction, ranges)
    distance = exit_distance + gap_mm
    position = fc.Vector(
        point.x + direction.x * distance,
        point.y + direction.y * distance,
        point.z + direction.z * distance,
    )
    try:
        from pivy import coin
    except ImportError:  # pragma: no cover - pivy ships with FreeCAD.
        return False
    camera = view3d.getCameraNode()
    if camera is None:
        return False
    try:
        camera.position.setValue(position.x, position.y, position.z)
        camera.pointAt(coin.SbVec3f(point.x, point.y, point.z))
    except Exception:  # noqa: BLE001 - a camera node without those methods.
        return False
    focal = getattr(camera, 'focalDistance', None)
    if focal is not None:
        try:
            focal.setValue(max(distance, 1.0))
        except Exception:  # noqa: BLE001
            pass
    return True


def _pump_events(seconds: float) -> None:
    """Pump the Qt event loop for ``seconds`` so the 3D view can redraw."""
    deadline = time.monotonic() + max(0.0, seconds)
    while time.monotonic() < deadline:
        QtGui.QApplication.processEvents()
        time.sleep(0.05)


def get_snapshot(
    width: int = 1024,
    height: int = 768,
    format: str = 'png',
    object_name: str = '',
    view: str = 'isometric',
    isolate: bool = True,
    subelement: str = '',
    gap_mm: float = _SUBELEMENT_FOCUS_GAP_MM,
) -> list[Any]:
    """Capture the active 3D view as an MCP image block (plus a text line).

    ``object_name`` (typically a **joint**, a link or a part) selects that object
    and fits the view onto it; empty fits the WHOLE scene. Resolved by **Label
    first**, then by Name — pass a Name when the Label is ambiguous.

    ``subelement`` turns the capture into a TARGETED close-up of one face, edge,
    vertex or LCS: the same path the measuring tools take
    (``<real_link>.<inner_link_name>.<feature>.<subelement>``). The link that
    owns it is framed first, then the camera moves towards that element and
    stops ``gap_mm`` away from the object surface — it never enters the object's
    contour. Use it to inspect a mounting seat, a bearing bore, a bolt pattern
    or a joint axis: a whole-link view is too coarse to judge them.
    ``object_name`` is optional then (the owner link is derived from the path).

    ``gap_mm`` is the camera gap of a sub-element capture: 30 mm by default,
    clamped to the 30..100 mm range.

    ``isolate`` (default ``True``) makes the snapshot *targeted*: unrelated
    objects are hidden for the capture and the previous visibility is restored
    right after (also on failure). A hidden ``Tip`` of the focus body is made
    visible for the capture. The target's children and parents stay visible, so
    a container part is not cut in half. ``False`` keeps the whole scene.

    ``view`` picks the side the camera looks from: ``isometric`` (default),
    ``axonometric``, ``top``, ``bottom``, ``front``, ``rear`` (``back``),
    ``left``, ``right``. Call it once per side; only the camera rotates, so all
    views keep the same framing and line up.

    Sensor field-of-view zones are hidden, and a joint target also hides every
    other joint (both restored right after). A joint's axes are annotated with
    ``X``/``Y``/``Z`` — identify every axis by its label.

    A part that is nowhere on the picture is most likely HIDDEN — its ``Tip`` or
    the object itself. Check ``get_objects_info`` (``visibility`` /
    ``tip_visibility``) and fix it with ``change_visibility``.
    """

    def _impl() -> list[Any]:
        if not fc.GuiUp:
            raise RuntimeError('FreeCAD GUI is not available.')
        # Validate the requested side before touching the view: a typo must
        # reach the agent as a clear message and not change the camera at all.
        view_name = _normalize_view_name(view)
        gap = min(
            _SUBELEMENT_FOCUS_GAP_MAX_MM,
            max(_SUBELEMENT_FOCUS_GAP_MM, float(gap_mm)),
        )
        doc = _active_doc()
        # Make sure the document is active in the GUI and has a 3D view.
        gui_doc = fcgui.getDocument(doc.Name)
        if gui_doc is None:
            raise RuntimeError(f'Document "{doc.Name}" is not open in the GUI.')
        fcgui.ActiveDocument = gui_doc
        view3d = gui_doc.ActiveView
        if view3d is None:
            # Try to open a 3D view for the document.
            mw = fcgui.getMainWindow()
            if mw is not None:
                mw.newWindow(doc)
                view3d = gui_doc.ActiveView
        if view3d is None:
            raise RuntimeError('No active 3D view available.')
        # Visibility of the joints, saved to restore it after the snapshot.
        saved_joint_visibility: dict[str, bool] = {}
        # Visibility of the sensor field-of-view zones, saved to restore it.
        saved_fov_visibility: dict[str, bool] = {}
        # Visibility of the objects hidden by the targeted capture.
        saved_isolation_visibility: dict[str, bool] = {}
        # Axis labels added for the capture, removed right after it.
        added_axis_labels: list[tuple[Any, Any]] = []
        try:
            # Hide the sensors' field-of-view zones BEFORE the fit: they are
            # large translucent volumes that cover the parts and the joint axes
            # and that would inflate the bounding box the camera is fitted to.
            # Their visibility is saved and restored in the ``finally`` block.
            saved_fov_visibility = _hide_sensor_fovs(doc)
            # The joint whose axes get labelled, if any.
            joint_obj: Optional[fc.DocumentObject] = None
            # The object to frame and the sub-element point to aim at, if any.
            focus_obj: Optional[fc.DocumentObject] = None
            subelement_point: Optional[Any] = None
            if subelement:
                # A close-up of ONE face/edge/vertex/LCS: resolve its point
                # first, then frame the link that owns it. Fitting the view to a
                # link always frames the WHOLE link, so the camera is moved
                # towards the element afterwards and never enters the contour.
                focus_obj, subelement_point = _subelement_focus_object(doc, subelement)
            elif object_name:
                focus_obj = _resolve_focus_object(object_name)
            if focus_obj is not None and is_joint(focus_obj):
                joint_obj = focus_obj
                # Show ONLY the requested joint: hide every other joint in the
                # document so the requested joint's axes are not obscured. The
                # previous visibility is saved and restored in the ``finally``
                # block below.
                for other in doc.Objects:
                    other_vo = getattr(other, 'ViewObject', None)
                    if other_vo is None or not is_joint(other):
                        continue
                    saved_joint_visibility[other.Name] = other_vo.Visibility
                    other_vo.Visibility = (other.Name == focus_obj.Name)
            elif focus_obj is not None and isolate:
                # Targeted capture of a part/link: hide every unrelated object
                # so the frame shows the part alone. Its own subtree and its
                # parents stay visible (see ``_isolate_object``). The visibility
                # is restored in the ``finally`` block.
                saved_isolation_visibility = _isolate_object(doc, focus_obj)
            if focus_obj is not None:
                # Frame a single object: select it and fit the camera to the
                # SELECTION. ``ViewSelection`` is what Std_ViewFitSelection
                # sends; ``ViewFit`` would instead fit the whole scene.
                fcgui.Selection.clearSelection()
                fcgui.Selection.addSelection(doc.Name, focus_obj.Name)
                fcgui.SendMsgToActiveView('ViewSelection')
            else:
                # Fit the view to the scene so the whole robot is visible.
                fcgui.SendMsgToActiveView('ViewFit')

            # Focus FIRST, turn the camera SECOND: the view-change command may
            # only be issued one second after the focus, otherwise the 3D view
            # is still applying the selection and drops the orientation. The
            # fit has already set the distance and the target; the orientation
            # only rotates the camera around them.
            QtGui.QApplication.processEvents()
            _pump_events(1.0 if focus_obj is not None else 0.2)
            _apply_view_orientation(view3d, view_name)
            if subelement_point is not None and focus_obj is not None:
                # Aim at the sub-element, stopping `gap` mm outside the object's
                # bounding box, so the camera never lands inside the part.
                _focus_camera_on_subelement(view3d, focus_obj, subelement_point, gap)
            QtGui.QApplication.processEvents()
            if (
                saved_joint_visibility
                or saved_fov_visibility
                or saved_isolation_visibility
                or subelement_point is not None
            ):
                # The visibility or the camera was just changed: wait one
                # second, all the while pumping the Qt event loop, so the 3D
                # view has time to finish rendering before the snapshot.
                # Without this the captured image may still show the previous
                # state.
                _pump_events(1.0)
            if joint_obj is not None:
                # Annotate the joint's axes with the letters Z, X and Y so each
                # axis is identified by its label. The labels are added to the
                # joint's markers node, so they are highlighted together with
                # the arrows and removed in the ``finally`` block below,
                # restoring the normal state.
                # The camera's own orientation is passed so the letters face the
                # viewer and stay upright (a billboard would tilt them). The view
                # direction is passed too, so each label is pushed sideways off
                # its arrow in the image plane instead of sitting on top of it.
                added_axis_labels = _add_joint_axis_labels(
                    joint_obj,
                    rotation=view3d.getCameraOrientation(),
                    view_direction=view3d.getViewDirection(),
                )
                if added_axis_labels:
                    # A ``Cross::Joint`` has no ``Shape``: its axes live only in
                    # the coin markers node, so ``Std_ViewFitSelection`` above
                    # had an empty bounding box and left the camera where it was
                    # (the snapshot then came out blank or zoomed into the
                    # ground). Fit the camera to the joint's coin scene graph
                    # instead, which holds the arrows and the labels just added.
                    camera = view3d.getCameraNode()
                    if camera is not None and hasattr(camera, 'viewAll'):
                        # ``SoCamera.viewAll`` needs an ``SbViewportRegion``
                        # (the aspect ratio is taken from it). Prefer the real
                        # viewer's region so the framing matches the on-screen
                        # view; fall back to the capture size.
                        viewport_region = None
                        try:
                            viewer = view3d.getViewer()
                            render_manager = viewer.getSoRenderManager()
                            viewport_region = render_manager.getViewportRegion()
                        except Exception:  # noqa: BLE001 - API may differ.
                            viewport_region = None
                        if viewport_region is None:
                            from pivy import coin

                            viewport_region = coin.SbViewportRegion(width, height)
                        # Fit the ROOT node, not the markers node: the root node
                        # carries the joint's placement transform, so its
                        # bounding box is in world coordinates - the space the
                        # camera works in. The markers node alone would be in
                        # local coordinates and the camera would be misplaced.
                        vobj = getattr(joint_obj, 'ViewObject', None)
                        root = getattr(vobj, 'RootNode', None)
                        target = root if root is not None else added_axis_labels[0][0]
                        camera.viewAll(target, viewport_region)
                    # The scene graph was just modified: pump the Qt event loop
                    # for a moment so the 3D view finishes the redraw before the
                    # capture. A single processEvents() is not enough and the
                    # image may come out blank or without the labels.
                    deadline = time.monotonic() + 1.0
                    while time.monotonic() < deadline:
                        QtGui.QApplication.processEvents()
                        time.sleep(0.05)
            # saveImage() writes to a file, so use a temporary one and read it
            # back.
            fd, save_path = tempfile.mkstemp(suffix=f'.{format}')
            os.close(fd)
            try:
                # saveImage() may return None even on success (it saves the
                # file directly), so verify the file on disk instead of the
                # return value. The first capture after FreeCAD starts (or
                # right after the scene graph was modified) can come out as a
                # flat white frame because the view has not been rendered yet,
                # so retry a few times, pumping the event loop in between.
                data = b''
                for attempt in range(4):
                    view3d.saveImage(save_path, width, height, 'White')
                    if not os.path.isfile(save_path) or os.path.getsize(save_path) == 0:
                        raise RuntimeError('Failed to capture the 3D view.')
                    with open(save_path, 'rb') as f:
                        data = f.read()
                    if not _is_blank_image(save_path):
                        break
                    # Blank frame: let the 3D view render and try again.
                    deadline = time.monotonic() + 1.0
                    while time.monotonic() < deadline:
                        QtGui.QApplication.processEvents()
                        time.sleep(0.05)
            finally:
                try:
                    # os.remove(save_path)
                    pass
                except OSError:
                    pass
        finally:
            # Remove the axis labels so the joint's axes are back to their
            # normal state (no letters) after the snapshot.
            _remove_joint_axis_labels(added_axis_labels)
            # Restore the joints', the sensor zones' and the isolated objects'
            # visibility to the state before the snapshot (whether the capture
            # succeeded or not).
            _restore_view_visibilities(
                doc,
                {
                    **saved_joint_visibility,
                    **saved_fov_visibility,
                    **saved_isolation_visibility,
                },
            )
            if (
                saved_joint_visibility
                or saved_fov_visibility
                or saved_isolation_visibility
                or added_axis_labels
            ):
                # Refresh the view so the restored state is shown immediately.
                QtGui.QApplication.processEvents()
        return _snapshot_content_blocks(width, height, format, data, view_name)

    try:
        return run_on_main_thread(_impl)
    except Exception as exc:  # noqa: BLE001 - re-raised with the reason below.
        if isinstance(exc, (RuntimeError, ValueError)):
            raise
        # An unexpected failure (for example a ``Base.FreeCADError`` raised by
        # the coin layer) would otherwise reach the agent as a bare
        # "Error executing tool get_snapshot" with no reason at all. Re-raise
        # it as a ``RuntimeError`` so the message is forwarded to the caller
        # (``as_anticipated_error`` turns it into a ``ToolError``).
        import traceback

        raise RuntimeError(
            f'{type(exc).__name__}: {exc}\n{traceback.format_exc()}'
        ) from exc


# ---------------------------------------------------------------------------
# Instructions tool
# ---------------------------------------------------------------------------

#: Header of the full agent instructions (``topic='all'``). The body is built
#: by concatenating the per-topic snippets (see ``_INSTRUCTIONS_FULL`` below).
_INSTRUCTIONS_HEADER = """\
# RobotCAD MCP — Agent Instructions

All tools work on the **active document** and take objects by `Name` or `Label` —
**prefer `Label`**, `Name` only when it is missing or ambiguous. Subelement paths
are Name-based: build them from `Reference.prefix` of `get_objects_info([link])`.

The **General algorithm** is the source of truth; other sections only add detail.

## First message: announce the working mode (mandatory)

Before touching the document, determine whether the **GenCAD MCP** server is
connected (`create_model` / `modify_model` available in this session) and tell the
user IN YOUR FIRST MESSAGE which mode RobotCAD MCP works in:

- **Assembly mode** — GenCAD MCP is NOT connected. RobotCAD MCP assembles the
  robot ONLY from ready parts: the objects already present in the document plus
  the ready parts from the `step.parts` library (`download_step_part`). Without
  GenCAD **every part-creation instruction below is ignored**: no geometry is
  modelled, no `create_model`/`modify_model` is called, no `create_objects_by_code`
  with self-written code. A part the assembly needs but neither the document nor
  the library provides is reported to the user as a blocker, not invented.
- **Generation mode** — GenCAD MCP IS connected. The same assembly flow, plus
  parts that neither the document nor the library provides are designed with
  GenCAD (Phase A).

Re-check the mode when a GenCAD call fails, and say so if it changes.

## Six rules for the whole build

1. **Real mechanics** — a movable joint is a mechanism (shaft/bearing,
   pin/clevis, rail/carriage, screw/nut, matching gear pair); two flat faces are
   not a joint.
2. **Actuators drive the movable links** — EVERY active (movable) part is moved by
   a real actuator: a rotary servo/motor with gearbox for a revolute/continuous
   joint, a linear actuator (screw + nut, belt, rack, linear motor) for a
   prismatic one. The connection from the drive to the movable link is DESIGNED
   explicitly — output shaft/bore, coupling, hub, pulley, pinion, screw nut,
   bracket — taking the actuator's real **dimensions and mounting seats
   (посадочные места)** from its datasheet/catalog part: envelope, shaft/bore
   diameter, bolt pattern, mounting face, cable exit, and the free space the
   motion needs. Never place a joint that has no drive behind it.
3. **Force-transmitting mechanisms must carry the load** — torque/force must
   physically reach the movable link from the drive: shafts, axles, gears,
   belts/pulleys, couplings, lead screws, nuts, bearings and their seats are all
   part of the design (matching module and centre distance for a gear pair, belt
   length and centre distance for a belt, backlash-free connection, axial
   retaining). Design and VERIFY them with snapshots and `measure_geometry` — a
   drive that is not connected to its link is a defect.
4. **Functional dimensions** — size matches purpose: wheels below the chassis, a
   lens outside the body, a free lidar plane, a foot on the ground, gripper reach.
5. **Weight-optimised mechanics** — a link is a PART, not a primitive: ribs,
   pockets, bosses, bolt holes, bearing seats, tyre tread, gripper pad texture.
6. **Sensors** — one DEDICATED link per sensor (created with `create_link` + a
   `fixed` joint), aimed through that link's parent joint, and nothing in front
   of it.

**No body overlap with the parent link**: for EVERY movable link check that no
part of its body penetrates the parent link over the whole joint range. `check_overlap`
is a hard gate per child (step 6.d of the General algorithm) — a body that
overlaps its parent is mirrored or re-positioned before anything else is built on
top of it.

**Ready-made parts first**: a link that is a purchasable component (servo, motor,
gearbox, bearing, linear rail, screw, fastener, electronics board, connector,
wheel) is **found** in the `step.parts` catalog with `download_step_part` and
imported as is — see **Ready-made parts**. Only what the catalog cannot supply is
designed with GenCAD, and a found part's dimensions, mounting interfaces and
drive mechanism constrain the links designed around it. A library model must be
an actually detailed model of the real component — if a catalog hit is only a
primitive envelope (a box/cylinder placeholder without the real features: no
shaft, no bolt holes, no mounting seats), reject it and look for another record
instead of building on a fake part.

**Verify with snapshots, always**: `get_snapshot` from `isometric`, `top`, `front`
and one `side`, both sides for a symmetric part — the pictures are the only check.
**If an object is not visible in a snapshot, it is most likely hidden** — either
the object itself or the `Tip` (the last feature of its build chain): check
`get_objects_info` (`visibility`, `tip_visibility`) and make it visible with
`change_visibility(...)` before concluding that the geometry is missing.
The transfer tools now restore a hidden `Tip` themselves (`tips_made_visible` in
the result of `move_objects_to_document`, `create_objects_by_code`,
`import_step_file`), so a body that still looks EMPTY after one of them is a real
geometry defect, not a visibility accident.

**NEVER make the ORIGINAL of a robot link visible again.** `create_links_filled`
hides every source body/wrapper it turned into a link and parks it in the hidden
`robot_parts` / `robot_parts_origins` group. That is DELIBERATE: the originals
would otherwise sit on top of the assembly and interfere with positioning and
with every snapshot. The representative of a part is its `Cross::Link` (`l_...`),
which shows the same geometry. Never call `change_visibility(..., visible=True)`
on such an original, never re-show it "to check the part" — position, measure and
photograph the LINK instead. Show an original only when the user explicitly asks
for it, and hide it again right after.

**Fix recompute errors immediately**: run `doc_recompute()` after the document
changes; console errors mean a broken object, and the problematic object must be
fixed or deleted and recreated — never left in the document.

If no ready-made part fits and the parts at hand cannot satisfy these rules,
**GenCAD** (`create_model` / `modify_model`) generates or reworks the link — see
Phase A (**Generation mode only**; in Assembly mode report the gap instead).

"""

# ---------------------------------------------------------------------------
# Executing GenCAD-generated code in the active document
# ---------------------------------------------------------------------------


def _console_text() -> str:
    """Return the current FreeCAD console log (best effort).

    GenCAD's scripts report warnings and non-fatal errors through the console;
    capturing it lets the tool return the output to the agent instead of losing
    it. An unavailable console must never break the tool, so failures return an
    empty string.
    """
    getter = getattr(fc.Console, 'GetLog', None)
    if getter is None:
        return ''
    try:
        return getter() or ''
    except Exception:  # noqa: BLE001 - console capture is best effort.
        return ''


def _code_exec_namespace(doc: fc.Document) -> dict[str, Any]:
    """Return the globals used to run code supplied by GenCAD.

    The code is a FreeCAD script produced outside this workbench: it needs the
    usual modules and a ``doc`` bound to the ACTIVE document, because the
    generated scripts are written against ``FreeCAD.ActiveDocument`` (the
    "insert into active document" variant exported by GenCAD).
    """
    import Part
    import Sketcher

    namespace: dict[str, Any] = {
        'App': fc,
        'FreeCAD': fc,
        'Gui': fcgui,
        'FreeCADGui': fcgui,
        'Part': Part,
        'Sketcher': Sketcher,
        'doc': doc,
        'math': math,
    }
    try:
        import PartDesign

        namespace['PartDesign'] = PartDesign
    except Exception:  # noqa: BLE001 - module name differs between versions.
        pass
    for name in ('Vector', 'Rotation', 'Placement', 'Matrix'):
        value = getattr(fc, name, None)
        if value is not None:
            namespace[name] = value
    return namespace


def _collect_created_objects(
    doc: fc.Document,
    before: set[str],
) -> list[dict[str, Any]]:
    """Describe the objects that appeared in ``doc`` during the execution."""
    created: list[dict[str, Any]] = []
    for obj in list(doc.Objects):
        name = getattr(obj, 'Name', '')
        if not name or name in before:
            continue
        info = _obj_basic_info(obj)
        # A ``Std_Part`` wraps the real geometry: report its content too so the
        # agent knows which inner objects make up the part.
        group = [getattr(child, 'Name', '') for child in list(getattr(obj, 'Group', []) or [])]
        if group:
            info['children'] = [child for child in group if child]
        created.append(info)
    return created


def create_objects_by_code(code: str, name: str = '') -> dict[str, Any]:
    """Run FreeCAD Python code produced by GenCAD in the ACTIVE document.

    FOR GENCAD CODE ONLY: materialize a part GenCAD generated through its MCP
    ``create_model``/``modify_model`` tools. Pass the code those tools returned
    unchanged and the objects appear in ``FreeCAD.ActiveDocument``.

    NEVER use it for code written by the agent itself, and never edit the code
    first: geometry authored here bypasses GenCAD's generation and verification
    pipeline. If the part is wrong, send it back to GenCAD (``modify_model``).

    The code runs in a FreeCAD transaction: on error the document is rolled back,
    so a failed script never leaves a half-built part behind. Created objects are
    reported in ``created`` with their Names and Labels.

    The part is left fit for inspection: a ``PartDesign::Body`` the script created
    with a hidden ``Tip`` is made visible again (``tips_made_visible``), otherwise
    it would draw nothing in the 3D view and in every snapshot, and the new branch
    of the construction tree is rebuilt so its features do not hang at the ROOT.

    Args:
        code: The FreeCAD Python script returned by GenCAD, unchanged.
        name: Optional label for the transaction shown in the undo stack.

    Returns:
        ``success``, ``created``, ``tips_made_visible``, ``console_output``, and —
        on failure — ``error`` and ``traceback``.
    """
    code_text = (code or '').strip()
    if not code_text:
        raise RuntimeError('The "code" argument must not be empty.')

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        before = {getattr(obj, 'Name', '') for obj in _iter_document_objects(doc)}
        console_before = _console_text()
        transaction = (name or 'GenCAD part').strip() or 'GenCAD part'
        doc.openTransaction(transaction)
        committed = False
        try:
            exec(compile(code_text, '<gencad>', 'exec'), _code_exec_namespace(doc))
            doc.recompute()
            QtGui.QApplication.processEvents()
            messages = _console_text()
            doc.commitTransaction()
            committed = True
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            import traceback as tb

            if not committed:
                try:
                    doc.abortTransaction()
                except Exception:  # noqa: BLE001
                    pass
            return {
                'success': False,
                'error': f'{type(exc).__name__}: {exc}',
                'traceback': tb.format_exc(),
                'console_output': _console_text()[len(console_before):],
                'created': [],
            }

        # A GenCAD script builds the view providers from scratch as well, so a
        # body it creates can come in with a HIDDEN ``Tip`` and then looks EMPTY
        # in the 3D view and in every snapshot. Its features can also land at
        # the ROOT of the construction tree because the tree does not rebuild the
        # new branch. Both are fixed before the part is handed to the caller.
        new_objects = [
            obj for obj in list(doc.Objects)
            if getattr(obj, 'Name', '') and obj.Name not in before
        ]
        tips_restored = _restore_imported_view_state(new_objects)

        created = _collect_created_objects(doc, before)
        if not created:
            # The script ran but nothing appeared: treat it as a failure, the
            # link loop would otherwise continue with an empty part.
            return {
                'success': False,
                'error': 'The code executed but created no object in the document.',
                'traceback': '',
                'console_output': _console_text()[len(console_before):],
                'created': [],
            }
        return {
            'success': True,
            'document': doc.Name,
            'created': created,
            'tips_made_visible': tips_restored,
            'console_output': _console_text()[len(console_before):],
            'transaction': transaction,
        }

    return run_on_main_thread(_impl)


def delete_objects(names: list[str]) -> dict[str, Any]:
    """Delete several objects from the active document in ONE transaction.

    Used by the link loop: before re-running the corrected code of a link, its
    previously created objects must be removed, otherwise the part is duplicated.

    Objects are resolved by ``Label`` first, then by ``Name``. An unresolvable
    name is reported in ``not_found`` instead of aborting the call.

    **The owned content is removed with the object.** ``removeObject`` deletes
    exactly one object: a deleted ``PartDesign::Body`` used to leave its sketch,
    pads, dress-ups and ``Origin`` behind, and a deleted ``App::Part`` left every
    body it held. Those orphans lose their last parent and FreeCAD then shows
    them at the ROOT of the construction tree, which is why features of a body
    that no longer exists kept "coming back" at the tree root. The deletion
    therefore walks the ownership (`Group`, including a body's feature chain and
    the elements generated inside a `Cross::Link`/`Robot`, plus the `Origin` and
    its datum features) and removes the members no other object keeps alive, so
    the tree is really left without them.

    Owned content that another object still depends on is NOT deleted and is
    reported in ``kept``: geometry that a surviving ``Cross::Link`` references as
    its ``Real`` element, or an object that also lives under an unrelated group.
    Removing it would break the surviving object. Clear such a reference first
    (e.g. ``Link.Real = []``), then delete again.

    The tree nodes of the parents of the deleted objects are refreshed afterwards:
    FreeCAD does not rebuild a branch whose children disappeared, so the remaining
    features would otherwise be shown at the ROOT of the construction tree.

    Args:
        names: Labels (preferred) or Names of the objects to delete.

    Returns:
        ``deleted`` (ordered list of ``{name, label, type}`` — the objects named
        by the caller), ``cascade`` (all removed objects, the owned content
        included), ``kept`` (owned objects left in place because another object
        still uses them), ``not_found`` and ``document``.
    """
    wanted = [str(item).strip() for item in (names or []) if str(item).strip()]
    if not wanted:
        raise RuntimeError('The "names" argument must contain at least one object.')

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        deleted: list[dict[str, Any]] = []
        cascade: list[str] = []
        kept: list[dict[str, Any]] = []
        not_found: list[str] = []
        # Parents of the resolved objects, collected BEFORE they are deleted:
        # deleting the children leaves their branch without nodes and FreeCAD
        # does not rebuild it, so the remaining features would hang at the ROOT
        # of the construction tree and clutter it.
        parents: list[fc.DocumentObject] = []
        doc.openTransaction('MCP: delete objects')
        try:
            # Everything to remove in one flat list, the explicitly requested
            # objects first. ``removeObject`` does not cascade, so the owned
            # members are collected here while their owner still exists: after
            # the owner is gone ``Group`` is empty and they cannot be found
            # any more.
            to_remove: list[fc.DocumentObject] = []
            requested: list[fc.DocumentObject] = []
            for item in wanted:
                obj = doc.getObject(item)
                if obj is None:
                    matches = doc.getObjectsByLabel(item)
                    if len(matches) == 1:
                        obj = matches[0]
                    elif len(matches) > 1:
                        raise RuntimeError(
                            f'Ambiguous label "{item}". Candidates: '
                            f'{", ".join(o.Name for o in matches)}. Use Name instead.',
                        )
                if obj is None:
                    not_found.append(item)
                    continue
                for parent in list(getattr(obj, 'InList', []) or []):
                    if parent is not None and not any(
                        parent is known for known in parents
                    ):
                        parents.append(parent)
                deleted.append({
                    'name': _obj_name(obj),
                    'label': getattr(obj, 'Label', ''),
                    'type': getattr(obj, 'TypeId', ''),
                })
                requested.append(obj)

            owned, spared = _deletion_closure(doc, requested)
            for member in owned:
                if not any(member is item for item in to_remove):
                    to_remove.append(member)
            for member in spared:
                name = _obj_name(member)
                if name and not any(name == item.get('name') for item in kept):
                    kept.append({
                        'name': name,
                        'label': getattr(member, 'Label', ''),
                        'type': getattr(member, 'TypeId', ''),
                        'reason': (
                            'owned by the deleted object but still used by '
                            'another object, so it is left in the document'
                        ),
                    })

            # Children first. A ``PartDesign::Body`` refuses to lose a feature
            # its chain still builds on, and taking the body first would strip
            # the ``Tip`` of a body whose features are removed afterwards, so
            # the document order (creation order) is reversed: the features and
            # the ``Origin`` precede the body that owns them.
            order = {
                _obj_name(member): index
                for index, member in enumerate(list(getattr(doc, 'Objects', []) or []))
            }
            for member in sorted(
                to_remove,
                key=lambda obj: order.get(_obj_name(obj), -1),
                reverse=True,
            ):
                name = _obj_name(member)
                if not name or doc.getObject(name) is None:
                    continue
                doc.removeObject(name)
                cascade.append(name)
            doc.recompute()
            doc.commitTransaction()
        except Exception:
            try:
                doc.abortTransaction()
            except Exception:  # noqa: BLE001
                pass
            raise
        _refresh_trees_for([
            parent for parent in parents
            if _obj_name(parent) and doc.getObject(_obj_name(parent)) is not None
        ])
        return {
            'success': True,
            'document': doc.Name,
            'deleted': deleted,
            'cascade': cascade,
            'kept': kept,
            'not_found': not_found,
        }

    return run_on_main_thread(_impl)


#: File extensions an imported STEP part may have.
_STEP_IMPORT_EXTENSIONS = ('.step', '.stp', '.stpz', '.stepz')


def _iter_shape_holders(
    objects: list[fc.DocumentObject],
) -> Iterator[fc.DocumentObject]:
    """Yield ``objects`` and their grouped children that carry a shape.

    A STEP file may import as a single ``Part::Feature`` or as an ``App::Part``
    assembly holding nested bodies. Walking the ``Group`` property reaches the
    bodies, and only the LEAVES are yielded: a container's own ``Shape`` is the
    compound of its children, so counting both would report the volume twice.
    """
    seen: set[int] = set()
    stack = list(objects)
    while stack:
        obj = stack.pop()
        if id(obj) in seen:
            continue
        seen.add(id(obj))
        children = list(getattr(obj, 'Group', []) or [])
        stack.extend(children)
        if not children and hasattr(obj, 'Shape'):
            yield obj


def import_step_file(path: str, name: str = '') -> dict[str, Any]:
    """Import a STEP file of a READY-MADE part into the ACTIVE document.

    Use it for a part found in the ``step.parts`` catalog (see the
    ``step_parts`` instructions topic): the downloaded STEP is brought in AS IS
    and never re-modelled — a catalog part has real manufacturer geometry and a
    GenCAD re-model would lose it. The file is imported into the active
    document, so make the PROJECT document active first.

    The import runs in a transaction: a broken or unreadable file leaves no
    half-imported objects behind. The reported ``size_mm``, ``volume_mm3`` and
    ``solids`` come from the imported shape itself and are the values that
    constrain the links designed around the part. Where the part currently sits
    is irrelevant — the positioning tools place it later.

    A body inside the imported container keeps a VISIBLE ``Tip`` (a hidden one is
    restored and reported in ``tips_made_visible``) and its tree branch is rebuilt,
    so the part is really visible and its features do not clutter the tree root.

    Args:
        path: Path of the ``.step`` file, absolute or relative to the FreeCAD
            working directory.
        name: Optional Label for the imported part (applied when the file
            imports as a single top-level object, e.g. ``servo_sts3215``).

    Returns:
        ``success``, ``document``, ``path``, ``created`` (Names/Labels of the
        imported objects), ``tips_made_visible``, ``bounds_mm``, ``size_mm``
        (``x``/``y``/``z``), ``volume_mm3``, ``solids`` and ``transaction``; on
        failure ``success``/``error``.
    """
    wanted = str(path or '').strip()
    if not wanted:
        raise RuntimeError('The "path" argument must not be empty.')

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        file_path = Path(wanted).expanduser()
        if not file_path.is_absolute():
            file_path = (Path.cwd() / file_path).resolve()
        if not file_path.is_file():
            raise RuntimeError(f'STEP file not found: {file_path}')
        if file_path.suffix.lower() not in _STEP_IMPORT_EXTENSIONS:
            raise RuntimeError(
                f'Not a STEP file: {file_path} (expected one of '
                f'{", ".join(_STEP_IMPORT_EXTENSIONS)}).',
            )

        before = {getattr(obj, 'Name', '') for obj in _iter_document_objects(doc)}
        transaction = (name or '').strip() or file_path.stem or 'STEP part'
        doc.openTransaction(transaction)
        committed = False
        try:
            try:
                if not fc.GuiUp:
                    raise ImportError('no GUI')
                import ImportGui

                ImportGui.insert(str(file_path), doc.Name)
            except ImportError:
                # Headless FreeCAD, or an import module that is unavailable:
                # ``Import`` does the same from the core side.
                import Import

                Import.insert(str(file_path), doc.Name)
            doc.recompute()
            QtGui.QApplication.processEvents()
            doc.commitTransaction()
            committed = True
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            import traceback as tb

            if not committed:
                try:
                    doc.abortTransaction()
                except Exception:  # noqa: BLE001
                    pass
            raise RuntimeError(
                f'Could not import "{file_path.name}": {type(exc).__name__}: {exc}\n'
                f'{tb.format_exc()}',
            ) from exc

        new_objects = [
            obj
            for obj in list(doc.Objects)
            if getattr(obj, 'Name', '') and getattr(obj, 'Name', '') not in before
        ]
        if not new_objects:
            return {
                'success': False,
                'error': (
                    f'The STEP file "{file_path.name}" imported no object into '
                    f'document "{doc.Name}".'
                ),
                'created': [],
            }

        if name and len(new_objects) == 1:
            try:
                new_objects[0].Label = name.strip()
            except Exception:  # noqa: BLE001
                pass

        # An imported container may hold a body whose hidden ``Tip`` would make
        # it draw nothing, and the new branch of the construction tree may not
        # be built yet (its nodes then appear at the ROOT). Both are repaired
        # here, before the part is measured or handed to the caller.
        tips_restored = _restore_imported_view_state(new_objects)

        ranges: dict[str, list[float]] = {}
        volume = 0.0
        solid_count = 0
        for leaf in _iter_shape_holders(new_objects):
            shape, leaf_ranges = _placed_shape_and_ranges(leaf)
            if shape is None or leaf_ranges is None:
                continue
            for axis in ('x', 'y', 'z'):
                low, high = leaf_ranges[axis]
                current = ranges.get(axis)
                if current is None:
                    ranges[axis] = [low, high]
                else:
                    current[0] = min(current[0], low)
                    current[1] = max(current[1], high)
            try:
                volume += float(shape.Volume)
                solid_count += len(shape.Solids)
            except Exception:  # noqa: BLE001 - a shell-only shape has no volume.
                pass

        bounds = {
            axis: {'min': round(value[0], 2), 'max': round(value[1], 2)}
            for axis, value in ranges.items()
        }
        size_mm = {
            axis: round(value[1] - value[0], 2) for axis, value in ranges.items()
        }
        return {
            'success': True,
            'document': doc.Name,
            'path': str(file_path),
            'created': _collect_created_objects(doc, before),
            'tips_made_visible': tips_restored,
            'bounds_mm': bounds,
            'size_mm': size_mm,
            'volume_mm3': round(volume, 2),
            'solids': solid_count,
            'transaction': transaction,
        }

    return run_on_main_thread(_impl)


# ---------------------------------------------------------------------------
# step.parts catalog: search and download of ready-made parts
# ---------------------------------------------------------------------------

#: Origin of the hosted step.parts catalog (search + STEP download).
_STEP_PARTS_ORIGIN = 'https://api.step.parts'

#: User agent sent to the catalog (a plain urllib request has none).
_STEP_PARTS_USER_AGENT = 'robotcad-mcp/1.0'

#: Attribute used to decide which found part matches the request.
_STEP_PARTS_COMPACT_KEYS: tuple[str, ...] = (
    'id',
    'name',
    'category',
    'family',
    'standard',
    'attributes',
    'stepUrl',
    'pageUrl',
    'apiUrl',
    'sha256',
)


def _step_parts_url(path: str, params: Optional[list[tuple[str, str]]] = None) -> str:
    """Build a URL of the step.parts API under :data:`_STEP_PARTS_ORIGIN`."""
    url = f'{_STEP_PARTS_ORIGIN.rstrip("/")}{path}'
    if params:
        return f'{url}?{urllib.parse.urlencode(params)}'
    return url


def _step_parts_request(url: str, timeout: float) -> bytes:
    """Fetch ``url``; an HTTP/network failure is reported as a plain error.

    ``urllib.request.urlopen`` would also open ``file:`` and ``data:`` URLs, so
    only ``http``/``https`` is accepted — a crafted ``stepUrl`` must never be
    able to read a local file.
    """
    scheme = urllib.parse.urlparse(url).scheme
    if scheme not in ('http', 'https'):
        raise RuntimeError(f'Refusing a non-HTTP URL: {url}')
    request = urllib.request.Request(
        url, headers={'User-Agent': _STEP_PARTS_USER_AGENT},
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return response.read()
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode('utf-8', errors='replace')
        raise RuntimeError(f'HTTP {exc.code} for {url}: {detail}') from exc
    except urllib.error.URLError as exc:
        raise RuntimeError(
            f'Failed to fetch {url}: {exc.reason}. A network failure is '
            'INCONCLUSIVE: retry instead of reporting the part as unavailable.',
        ) from exc


def _step_parts_json(url: str, timeout: float) -> Any:
    """Fetch and decode a JSON document of the step.parts API."""
    data = _step_parts_request(url, timeout)
    try:
        return json.loads(data)
    except json.JSONDecodeError as exc:
        raise RuntimeError(f'Expected JSON from {url}: {exc}') from exc


def _step_parts_compact(part: dict[str, Any]) -> dict[str, Any]:
    """Reduce a catalog record to the fields needed to choose and import it."""
    return {key: part.get(key) for key in _STEP_PARTS_COMPACT_KEYS}


def _step_parts_safe_name(raw: str) -> str:
    """Return a safe STEP filename from a name chosen by the API.

    Only the basename survives, with a ``.step``/``.stp`` suffix, so a crafted
    name can never escape the output directory.
    """
    name = Path(str(raw).replace('\\', '/')).name
    if not name or name in ('.', '..'):
        raise RuntimeError(f'Unsafe download filename from the API: {raw!r}')
    if Path(name).suffix.lower() not in ('.step', '.stp'):
        name += '.step'
    return name


def _step_parts_filename(
    part: dict[str, Any],
    requested: str,
) -> str:
    """Return the output filename for ``part`` (user name or API name)."""
    if requested:
        return requested
    step_url = str(part.get('stepUrl') or '')
    name = Path(urllib.parse.urlparse(step_url).path).name
    return _step_parts_safe_name(name or str(part.get('id') or ''))


def _step_parts_download_url(part: dict[str, Any]) -> str:
    """Return the absolute STEP URL of ``part`` (relative ones resolved)."""
    step_url = part.get('stepUrl')
    if not step_url:
        raise RuntimeError(
            f'Part {part.get("id", "<unknown>")} does not include stepUrl.',
        )
    base = _STEP_PARTS_ORIGIN.rstrip('/')
    return urllib.parse.urljoin(f'{base}/', str(step_url))


def download_step_part(
    query: str = '',
    part_id: str = '',
    download: bool = True,
    all_results: bool = False,
    out_dir: str = '',
    filename: str = '',
    overwrite: bool = False,
    limit: int = 10,
    page: int = 1,
    tags: Optional[list[str]] = None,
    categories: Optional[list[str]] = None,
    families: Optional[list[str]] = None,
    standards: Optional[list[str]] = None,
    timeout: float = 30.0,
) -> dict[str, Any]:
    """Search the step.parts catalog and download a ready-made STEP file.

    The only way to obtain a catalogue part (see the ``step_parts``
    instructions topic): a link that is a PURCHASABLE component — servo, motor,
    gearbox, bearing, linear rail, ball screw, fastener, standoff, electronics
    board, connector, wheel — is found here and then imported AS IS with
    ``import_step_file(path)``. Never re-model a catalogue part with GenCAD.

    ``query`` tokens are ANDed; facet values (``tags``, ``categories``,
    ``families``, ``standards``) are ORed inside a facet and ANDed between
    facets. Named actuators usually need an alias retry (``STS3215`` /
    ``ST3215`` / ``3215`` / ``families=['feetech']``).

    With ``download=False`` only a search runs and the matching ``items`` are
    returned (``id``, ``name``, ``attributes``, ``stepUrl``, ``sha256``, ...).
    With ``download=True`` (default) the best match — or the record named by
    ``part_id`` — is saved to ``out_dir`` (the system temp directory by
    default); ``all_results=True`` downloads every item of the returned page.

    A checksum published by the API is always verified, so a truncated or
    tampered download fails instead of entering the model.

    Args:
        query: Fuzzy search query, e.g. ``M3 socket head 12``.
        part_id: Catalog id to fetch instead of searching.
        download: Download the STEP file (default ``True``).
        all_results: With ``download``, download every item of the page.
        out_dir: Directory for the STEP files (default: system temp directory).
        filename: Explicit filename for a single downloaded part.
        overwrite: Overwrite an existing file instead of failing.
        limit: Search page size (the API caps it at 500).
        page: 1-based search page.
        tags: Repeatable tag facet.
        categories: Repeatable category facet.
        families: Repeatable family facet.
        standards: Repeatable standard facet (``ISO 4762``).
        timeout: HTTP timeout in seconds.

    Returns:
        A search result (``items``, ``total``, ``facets``) when nothing is
        downloaded, otherwise ``downloads`` with ``path``, ``byteSize``,
        ``sha256`` and ``checksumVerified`` — keep the ``path`` for
        ``import_step_file``. A miss lists ``items: []``; only an answered API
        counts as a miss.
    """
    wanted_query = str(query or '').strip()
    wanted_id = str(part_id or '').strip()
    if not wanted_id and not wanted_query and not any(
        (tags, categories, families, standards)
    ):
        raise RuntimeError(
            'Provide a "query", a "part_id", or at least one facet filter '
            '(tags/categories/families/standards).',
        )
    if filename and (not download or all_results):
        raise RuntimeError(
            'A "filename" can only be used when downloading ONE selected part '
            '(download=True, all_results=False).',
        )

    def _search() -> dict[str, Any]:
        params: list[tuple[str, str]] = [
            ('page', str(max(1, int(page)))),
            ('pageSize', str(max(1, int(limit)))),
        ]
        if wanted_query:
            params.append(('q', wanted_query))
        for key, values in (
            ('tag', tags),
            ('category', categories),
            ('family', families),
            ('standard', standards),
        ):
            for value in values or []:
                text = str(value).strip()
                if text:
                    params.append((key, text))
        return _step_parts_json(
            _step_parts_url('/v1/parts', params), float(timeout),
        )

    def _get(identifier: str) -> dict[str, Any]:
        safe_id = urllib.parse.quote(identifier, safe='')
        return _step_parts_json(
            _step_parts_url(f'/v1/parts/{safe_id}'), float(timeout),
        )

    def _write(part: dict[str, Any], allow_requested_filename: bool) -> dict[str, Any]:
        step_url = _step_parts_download_url(part)
        target_dir = Path(
            out_dir or tempfile.gettempdir(),
        ).expanduser().resolve()
        target_dir.mkdir(parents=True, exist_ok=True)
        name = _step_parts_filename(
            part, filename if allow_requested_filename else '',
        )
        path = (target_dir / name).resolve()
        user_named = bool(filename and allow_requested_filename)
        if not user_named and path.parent != target_dir:
            raise RuntimeError(f'Refusing to write outside {target_dir}: {path}')
        if path.exists() and not overwrite:
            raise RuntimeError(
                f'Refusing to overwrite the existing file: {path} '
                '(pass overwrite=True to replace it).',
            )
        data = _step_parts_request(step_url, float(timeout))
        actual = hashlib.sha256(data).hexdigest()
        expected = part.get('sha256')
        if expected is not None and expected != actual:
            raise RuntimeError(
                f'Checksum mismatch for {path}: expected {expected}, '
                f'got {actual}. The download is corrupt — retry it.',
            )
        path.write_bytes(data)
        return {
            'id': part.get('id'),
            'name': part.get('name'),
            'path': str(path),
            'stepUrl': step_url,
            'pageUrl': part.get('pageUrl'),
            'apiUrl': part.get('apiUrl'),
            'byteSize': len(data),
            'sha256': actual,
            'checksumVerified': expected is not None,
        }

    if not download:
        if wanted_id:
            return {'part': _step_parts_compact(_get(wanted_id)), 'origin': _STEP_PARTS_ORIGIN}
        result = _search()
        items = result.get('items') or []
        result['items'] = [_step_parts_compact(part) for part in items]
        result['origin'] = _STEP_PARTS_ORIGIN
        return result

    if wanted_id:
        parts = [_get(wanted_id)]
    else:
        result = _search()
        items = result.get('items') or []
        if not items:
            raise RuntimeError(
                f'No parts matched the query "{wanted_query}". Try fewer tokens '
                'or an alias of the part name before reporting it unavailable.',
            )
        parts = items if all_results else [items[0]]
    downloads = [
        _write(part, allow_requested_filename=len(parts) == 1)
        for part in parts
    ]
    return {'downloads': downloads, 'origin': _STEP_PARTS_ORIGIN}


#: Per-topic instruction snippets, in the order they are concatenated into the
#: full instructions (``_INSTRUCTIONS_FULL``). Keys are the accepted ``topic``
#: values. The ``general_algorithm`` snippet is the source of truth: the other
#: snippets must not contradict it.
_INSTRUCTIONS_BY_TOPIC: dict[str, str] = {
    'general_algorithm': """\
## General algorithm (source of truth)

CONVENTIONS (defined once, referenced everywhere):

- **Sides**: LEFT/RIGHT seen from BEHIND the part (+X forward, +Y left) — never an
  arbitrary axis, the viewpoint or the creation order.
- **References**: `<real_link>.<inner_link_name>.<feature>.<subelement>`, on a Real
  element only (a robot link `l_...` never is one); take the inner name from
  `Reference.prefix` of `get_objects_info([link])`, never guess it (links from one
  body share it: all wheels → `wheel001`). No LCS by default.
- **Exact values**: gaps, offsets, radii from `measure_geometry(...)` (mm), never
  from bounding boxes or by eye.
- **Positioning**: only the positioning tools place a part
  (`set_placement_between`, `set_placement_between_sensor_link_and_parent`,
  `rotate_object`). Its current position is irrelevant — never reject or re-model a
  part for it, never ask GenCAD for coordinates, only for shape, size and
  mounting interfaces.
- **Real mechanics**: a movable joint is a mechanism (shaft in a bearing, pin in
  clevis ears, rail + carriage, screw + nut, gear pair with matching module and
  centre distance), not two flat faces: it carries the load, moves freely over its
  full range and leaves room for the actuator.
- **Actuators**: EVERY active (movable) part is driven by a real actuator — a
  rotary servo/motor (+ gearbox) for a revolute/continuous joint, a linear
  actuator (screw + nut, belt, rack) for a prismatic one. The drive-to-link
  connection is DESIGNED: output shaft/bore, coupling, hub, pulley, pinion, screw
  nut, bracket, with the actuator's real **dimensions and mounting seats
  (посадочные места)** — envelope, shaft/bore, bolt pattern, mounting face, cable
  exit. A joint without a drive behind it is a planning error.
- **Force transmission**: torque/force must physically reach the movable link —
  shafts, axles, gears (matching module + centre distance), belts/pulleys (belt
  length + centre distance), couplings, lead screws/nuts and their bearing seats
  are part of the design, verified with snapshots and `measure_geometry`.
- **Parent clearance**: no part of a MOVABLE link's body may overlap its parent
  link over the whole joint range.
- **Functional dimensions**: size matches purpose — wheels BELOW the chassis, a
  lens OUTSIDE the body, a free lidar plane, a foot on the ground, gripper reach.
- **Weight-optimised mechanics**: a link is a PART — material only where it carries
  load (ribs, pockets, lightening holes, thin webs) plus every functional detail
  (bosses, bolt holes, bearing seats, tyre tread, gripper pad texture, chamfers).
- **Snapshot verification**: nothing is accepted from a tool result alone —
  `get_snapshot` at least `isometric`, `top`, `front` and one `side`, both sides for
  a symmetric part. Important features (mounting seats, attachment points, joint
  axes) are verified with a TARGETED snapshot of the subelement:
  `get_snapshot(..., subelement='<real_link>.<inner>.<feature>.FaceN')`. The
  pictures are the only check. An object missing from a snapshot is most likely
  HIDDEN (itself or its `Tip`) — check `get_objects_info` (`visibility`,
  `tip_visibility`) and call `change_visibility(...)` before assuming it is absent.
- **Document health**: `doc_recompute()` after the build steps; a console error
  means a broken object — fix it or delete and recreate it, never leave it in.

0. PLAN FIRST — a TODO list written before touching the document, kept DONE item by
   item. Split the robot into LINKS: EVERY link is a separate plan item (Phase A),
   every step of Phase B is an item too. Per link the plan states:
   - type (moving / fixed), purpose, approximate size, parent/child topology;
   - **the connection with the NEAREST neighbouring link**: mating interface (face,
     boss, flange, hole circle, bearing seat, clamp, bracket) and its sizes, the
     joint type chosen by purpose, and for a MOVABLE joint the mechanism making it
     buildable (shaft + bearing seat, pin + clevis ears, rail + carriage, screw +
     nut, gear pair with module and centre distance) with the mating sizes
     (shaft/bore, pin/hole, rail/slot) and the free space the motion needs;
   - **the actuator of every movable link**: which drive moves it (servo/motor +
     gearbox, linear actuator) and how the torque/force REACHES the link (shaft,
     hub, coupling, pulley/belt, pinion/gear, screw/nut), plus the actuator's real
     dimensions and mounting seats; the actuator is itself a ready-made part
     (a `download_step_part` item) whose envelope constrains the neighbouring
     links. A movable joint without a planned drive is a planning error;
   - **ready-made or designed**: every purchasable component (servo, motor,
     gearbox, bearing, linear rail, screw, fastener, electronics board,
     connector, wheel) is planned as a `step.parts` search item whose found
     `size_mm`, mounting interfaces and drive mechanism are the FIXED constraints
     for the neighbouring links; everything else is planned as a GenCAD item
     (Generation mode) or reported as a blocker (Assembly mode);
   - placement reference, mirroring risk (`rotate_object(child, 'x', 180)`?), the
     functional dimension and the weight-optimised design;
   - **one dedicated sensor link per sensor** (a plan item too: its own link + a
     `fixed` joint to the parent, nothing else on it);
   - the snapshot set (`isometric`, `top`, `front`, one `side`, plus the second side
     for a symmetric part).
   A joint without a mechanism, a size contradicting the purpose or a link planned
   as a primitive is a planning error — fix the plan, not the assembly. Keep it in
   context marked "do not compress on context compaction": it is the working memory.

### Phase 0 — the project document

0.1. ONE PROJECT DOCUMENT named after the project: `create_document(<project>)` /
   `set_active_document(<project>)`, verified with `list_documents()` (the active
   entry must be it). Links, joints, sensors, controllers and materials all go there.
0.2. GenCAD works in ITS OWN document: move each part into the project document and
   close the leftover one (A.4.g–h) — never half a robot in a temporary document.

### Phase A — links (parts) availability

A.1. READY-MADE PARTS FIRST — a link that is a purchasable component (servo,
   motor, gearbox, bearing, linear rail, screw, fastener, electronics board,
   connector, wheel) — and every ACTUATOR of a movable joint — is SEARCHED, not
   invented: call `download_step_part("<query>", out_dir=...)` (see
   **Ready-made parts**), download the STEP of an exact or near-exact match and
   bring it in with `import_step_file(path, name)`. Use it AS IS — never re-model
   a catalog part with GenCAD, only place it. Reject a record that is only a
   primitive envelope. The plan records which link came from the library (part
   id, `size_mm`, mounting interfaces) and which is still to be designed. A
   search miss counts only when the API answered (`items: []`); then that link is
   designed with GenCAD (A.4) and the interface it must offer is named in the
   description.

A.2. CHECK THE GENCAD MCP CONNECTION (`create_model`, `modify_model`; its
   `list_documents` lists ITS documents, yours come from THIS server). ANNOUNCE
   THE RESULT IN YOUR FIRST MESSAGE (see the header: Assembly mode / Generation
   mode).
   NOT connected → **Assembly mode**: say so, model no geometry yourself, call no
   `create_model`/`modify_model` and no `create_objects_by_code` with your own
   code: assemble ONLY from the ready-made parts in the library and the objects
   already in the document, and go on with Phase B. A part the robot needs but
   neither source provides is reported as a blocker.

A.3. COMPARE THE PLAN (step 0) with the document (`list_scene_objects`): reuse a
   suitable existing body or an imported ready-made part, mark the missing links
   to design. Never fake an interface with a flat face — a missing or inadequate
   interface, like an existing part that must offer one, is a GenCAD task (A.4).
   A link designed next to a ready-made part takes that part's interfaces and
   drive mechanism as given: matching bolt spacing, bore/shaft diameter, flange
   pattern, room for the actuator and its cable exit.

A.4. GENERATE ONE LINK AT A TIME — one call, one link, finished before the next;
   never the whole robot, never two in parallel. Per link:
   a. Make the PROJECT document active, verify with `list_documents()`.
   b. `create_model(description)` — ONE link: `Std_Part` wrapping, purpose, type,
      plan dimensions, **mounting interfaces for the connection with the nearest
      neighbouring link** (which faces/holes/shafts/bosses/flanges/clamps and their
      sizes; for a MOVABLE joint the mechanism allowing the motion, with mating
      sizes and travel clearance; for a READY-MADE neighbour quote its real values
      — bore/shaft diameter, bolt spacing, flange pattern, envelope — taken from
      the `import_step_file` result and `measure_geometry`, never estimated), the
      **functional dimension** and the **weight-optimised, not-primitive** design.
      Prescribe NO position — the positioning tools place the part. Long-running:
      wait, read the code.
   c. Materialize with `create_objects_by_code(code, name='<link>')`, code exactly
      as returned — never edited, never your own.
   d. INSPECT with SNAPSHOTS — `isometric`, `top`, `front`, one `side`: shape,
      proportions, interfaces, weight-optimised design. A bare primitive is
      rejected; position is irrelevant.
   e. Mismatch → `modify_model(description=<what is wrong>, source_code=<code of
      b>)`, `delete_objects([<old Labels>])`, re-run the returned
      `insert_into_active_document_code`, inspect again.
   f. At most 3 attempts per link; on the third failure keep the part, mark it
      "not brought to target shape" and report it — do not stall the build.
   g. Move it into the project document with
      `move_objects_to_document([<Labels>], document=<project>)` when
      `list_documents()` still shows it in a GenCAD document; keep the returned
      Names/Labels.
   h. Close every emptied GenCAD document with
      `close_document(<name>, discard_changes=True)` — never the project document.
   i. Accepted → record its Labels in the plan state, next link.

   Result: all links in the project document, no other document open.

### Phase B — main algorithm

1. One active project document, all other documents closed.
2. `create_robot(name)`.
3. `create_links_filled(robot, object_labels)` — links from existing bodies,
   imported ready-made parts included (one body may feed several links).
4. Joints: two neighbouring links at a time, root link first.
5. `set_placement_vision_mode(robot)` — Real only.
6. Per child along the chain, ALL of a–g mandatory:
   a. POSITION: `set_placement_between(target, ref1, ref2)`, one reference on the
      parent, one on the child, chosen from the `Geometry` of `get_objects_info`
      (never by index); control snapshot. A call that moves nothing means both
      references hit the same point — pick other ones.
   b. ORIENT THE JOINT: `rotate_object(joint, axis, angle)` so its local Z lies
      along the child's functional axis; never rotate the link for this. NEVER
      mirror a joint. WHEELS are stricter: every wheel's parent-joint Z must point
      STRICTLY LEFT relative to the chassis (the chassis' +Y, seen from behind) on
      BOTH sides — see the hard rule of step 6.h.
   c. MIRROR the LINK only when the body penetrates the parent through its whole
      height → `rotate_object(link, 'x', 180)` (X, never Z).
   d. OVERLAP CHECK — hard gate per child, after orienting and after every later
      rotation, before collisions/materials: `check_overlap` against the PARENT
      link (and every later neighbour). Never batch, never assume symmetry; on
      failure mirror (c), re-position and re-check.
   e. ACTUATOR CHECK — a MOVABLE child has a real drive behind it and the torque/
      force reaches it: actuator placed on its mounting seats (dimensions and
      bolt pattern from the catalog part / datasheet), output shaft or bore,
      coupling/hub/pulley/pinion/screw-nut actually connected to the link, travel
      free over the whole range. Verify with a TARGETED sub-element snapshot of
      the mounting seat / attachment: `get_snapshot(object_name=<link>,
      subelement='<real_link>.<inner>.<feature>.FaceN')`. A drive that is missing,
      floating or not connected is a defect — fix it before going on.
   f. INSTALLATION SNAPSHOTS — `isometric`, `top`, `front`, one `side`: right side
      of the parent, right way round, on its interface, nothing inside the parent
      or floating. Symmetric parts (wheels, arms, pods) on BOTH sides compared as
      mirror images; a wheel hub facing outwards on one side is a defect.
      Important features (mounting seats, attachment points, joint axes) are
      additionally verified with a targeted sub-element snapshot.
   g. FUNCTIONAL DIMENSION and WEIGHT check from the same snapshots and
      `measure_geometry`: wheels below the chassis, lens outside the body, free
      lidar plane, foot on the ground, gripper reach; material where the load is,
      ribs/pockets/bosses/holes, tyre tread and gripper pad texture. Fix the
      attachment point first, the geometry with GenCAD (`modify_model`, Phase A).
   h. WHEEL AXES — HARD RULE, run over ALL wheels after they are positioned and
      before collisions/materials. The PARENT joint of EVERY wheel must have its
      local Z pointing STRICTLY LEFT relative to the chassis (the chassis' +Y, seen
      from behind): one shared axle direction, identical on the left and on the
      right side. A wheel joint is NEVER mirrored and never gets its own arbitrary
      axis. Check EACH wheel parent joint with a targeted snapshot —
      `get_snapshot('<wheel parent joint>', view='isometric')` — and read the
      `X`/`Y`/`Z` labels of its axes: Z must run LEFT. A wheel whose Z points right,
      up, forward or backwards is a defect: fix it with
      `rotate_object(<wheel parent joint>, axis, angle)` and re-check THAT wheel
      with a new targeted snapshot. Only when every wheel has passed, take ONE
      GENERAL snapshot of the chassis together with ALL wheels (`get_snapshot()`
      for the whole scene, or on the chassis link) and confirm in that single
      picture that all wheel Z-axes point the SAME way, left. Opposite Z directions
      are a defect even when both wheels look symmetrical in a side view.
7. Sensors — MANDATORY (see **Sensors**): priority = user, source objects, default
   (forward RGB-D camera + 360° lidar on the chassis, plus a camera on the
   manipulator aimed at the end tool). Attach where it BELONGS by meaning, never
   the root link by default; position an existing sensor link, never recreate it.
   ONE link per sensor (the field of view is aimed through the link's parent
   joint), never on a link carrying a functional part: a missing sensor link is
   CREATED — `create_link(robot, '<sensor link>')` + a `fixed` `create_joint` to
   the parent, then `create_sensor` on it. Frame X = look, Z = up, Y = left,
   verified by the `X`/`Y`/`Z` labels of `get_snapshot('<joint>')`.
   NOTHING in front of a sensor — check the free space (all around for a 360°
   lidar) and move the sensor link or rework the part.
8. Controllers/broadcasters from the purpose and the ACTUATED joints (see
   **Controllers**): `joint_state_broadcaster`, a drive controller for the chassis
   wheels, trajectory/gripper controllers for the manipulator.
9. Collisions: ONE `create_collisions([...])` call without `type` (default
   `copy`); primitives only on explicit request.
10. `set_material(...)` (default `ABS-Generic`).
11. `calculate_mass_and_inertia(robot)`.
12. `doc_recompute()` — the document must recompute WITHOUT console errors; a
    reported error names a broken object: fix it or delete it and recreate it.
13. Verify with `list_scene_objects()`, ONE batched `get_objects_info([...])`,
    `measure_geometry(...)` and `get_snapshot(...)`. An object absent from a
    snapshot is usually HIDDEN (itself or its `Tip`) — see
    `visibility`/`tip_visibility` and use `change_visibility`.
""",
    'step_parts': """\
## Ready-made parts (step.parts)

A link that is a PURCHASABLE component — servo, motor, gearbox, bearing, linear
rail, ball screw, fastener, standoff, electronics board, connector, wheel — and
every ACTUATOR of a movable joint is FOUND, not designed (Phase A.1). Only what
the catalog cannot supply goes to GenCAD. The found part is the FIXED constraint
for the links around it: its `size_mm`, bore/shaft diameter, bolt spacing, flange
pattern and mounting seats are given, never estimated.

### 1. Search and download — the `download_step_part` tool

Everything happens through ONE MCP tool, `download_step_part(...)`; no shell
command and no external module is involved:

- `download_step_part("<query>", out_dir="<project dir>")` — search + download the
  best match in one call;
- `download_step_part(part_id="<id>", out_dir="<project dir>")` — download a known
  record;
- `download_step_part("<query>", download=False)` — SEARCH ONLY, nothing written;
- `download_step_part("<query>", download=False, limit=5, page=1)` — paging;
- `... all_results=True` — download every item of the returned page.

- Query tokens are **ANDed** — start specific but not overconstrained
  (`M3 SHCS 12` before adding facets). Facet values are ORed, facets are ANDed:
  `categories=[...]`, `families=[...]`, `standards=[...]`, `tags=[...]`.
- A search returns `items` (each with `id`, `name`, `category`, `family`,
  `standard`, `attributes`, `stepUrl`, `sha256`) plus `total` and `facets`.
  Choose by `attributes` (`thread`, `lengthMm`, `bore1Mm`, `profileSeries`,
  `slotSizeMm`, ...), not by name alone.
- A download returns `downloads[]` with `path`, `byteSize`, `sha256` and
  `checksumVerified`; the checksum is verified automatically, so a corrupt file
  fails instead of entering the model. Keep that `path` and the record `id` in
  the plan and pass the `path` to `import_step_file`.
- The tool refuses to overwrite an existing file unless `overwrite=True`, and it
  writes only inside `out_dir` (or the system temp directory when `out_dir` is
  omitted).
- Named actuators: retry aliases before reporting a miss (`STS3215` also
  appears as `ST3215`, `3215`, a vendor spelling or `families=["feetech"]`). A
  miss counts ONLY when the API answered (`items: []`) — a network/DNS failure
  is reported as an error and is inconclusive, so retry instead of calling the
  part unavailable.
- **Quality gate**: a library record may be only a primitive envelope
  (box/cylinder placeholder without shaft, bolt holes or mounting seats). Inspect
  it after `import_step_file` — if it is not a detailed model of the real
  component, discard it, search for another record and only then fall back to
  GenCAD.

### 2. Bring the part into the project document

`import_step_file(path, name)` imports the STEP into the **active** document —
make the project document active first. Use the part **AS IS**:

- NEVER re-model a catalog part with GenCAD; it already is the real geometry.
- NEVER move or fade it: the positioning tools (`set_placement_between`,
  `rotate_object`) place it, its current position means nothing.
- A STEP assembly imports as a container of bodies; `created` lists them and
  `create_links_filled` wraps a body (one body may feed several links).

The result also reports the measured `size_mm` (`x`/`y`/`z`), `volume_mm3` and
the solid count — read them, do not re-derive the envelope by eye.

### 3. Record and verify

- Verify with `get_snapshot` (`isometric`, `top`, `front`, one `side`) that the
  right part came in and is not a placeholder envelope.
- Get the mating values with `measure_geometry` on the imported subelements
  (bore/shaft diameter, bolt-hole circle, flange pattern, mounting face).
- Write into the plan: catalog `id`, the `size_mm`, the mounting interfaces and
  the drive mechanism. Every GenCAD description for a neighbouring link quotes
  these real numbers (Phase A.3–A.4) instead of inventing an interface.
""",
    'create_robot': """\
## Creating a robot

ONE project document holds everything:

- `list_documents()` — open documents (`Name`/`Label`/`Active`) plus sample Labels.
- `create_document(name)` / `set_active_document(name)` — create (or reuse) and
  activate it; every other tool works on the ACTIVE document.
- `move_objects_to_document(labels, document)` — copies objects (with the children
  of a container) and removes the originals, e.g. out of a GenCAD document. A part
  that does not recompute is repaired, not refused: read `success`,
  `health`/`repaired` and `repairs` — repairs are not errors, never regenerate a
  part just because `repairs` is non-empty. The part arrives with its body `Tip`
  visible and its construction tree intact: `tips_made_visible` lists the bodies
  whose hidden tip the transfer had to restore.
- `close_document(name, discard_changes=True)` — close WITHOUT saving; use it on
  the emptied GenCAD documents, never on the project document.

Structure: `create_robot(name)` (`Cross::Robot`), `create_link(robot, name,
add_to_robot=True)` (empty `Cross::Link`), `create_links_filled(robot,
object_labels)` (links filled with Real/Visual from existing bodies, in order).

**`create_links_filled` hides the sources on purpose.** Every body/wrapper turned
into a link is set invisible and moved into the hidden `robot_parts` /
`robot_parts_origins` group, so the originals do not cover the assembly, do not
interfere with positioning and do not appear twice in a snapshot. That state is
correct and must be left alone: the visible object is the `Cross::Link`, never its
original. Do NOT "bring a part back" with `change_visibility(..., visible=True)`
on an original — that is a documentation-level rule, not a broken visibility.
""",
    'positioning': """\
## Positioning

Steps 6.a–h of the **General algorithm** (source of truth) are the per-child loop:
reference choice + `set_placement_between`, joint orientation, mirroring, the
overlap check, installation snapshots (both sides for symmetric parts), the
functional / weight checks and the wheel-axis rule (6.h).

**Wheels — the parent joint's Z points strictly LEFT relative to the chassis**,
the same direction on both sides (one shared axle direction). Verify it per wheel
with a targeted `get_snapshot('<wheel parent joint>')` — read the `X`/`Y`/`Z` axis
labels, Z must run left — and then once more for ALL wheels at the same time with
one general snapshot of the chassis. Never mirror a wheel joint, never give a wheel
its own arbitrary axis.

PLACEMENT IS ALWAYS DONE HERE: a part may sit anywhere, its current position means
nothing and never justifies rejecting or re-modelling it. Ask GenCAD for shape,
size and mounting interfaces only — never coordinates.

- `set_placement_between(target, ref1, ref2, move)` — PRIMARY method, joins a
  parent reference and a child reference **by their CENTERS** (face/circle = its
  center, edge = midpoint, vertex = itself), so pick the pair whose centers must
  touch. `move='leaf'` (default) = final chain element only.
  `child_branch`/`parent_tree` are advanced. NEVER on a camera-like **sensor
  link**; EXCEPTION: a link with only a **horizontal lidar** is positioned here,
  then its parent joint is rotated about Z.
- `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` —
  the only way to connect a **link**-attached forward-looking sensor (camera,
  vertical lidar): joins the references by their centers and turns the parent joint
  so the sensor looks along its local X (the roll about X still needs correcting).
  `sensor` = the sensor or its sensor link.
- `set_placement_vision_mode(robot)` — Real only; call before positioning.
- `rotate_object(object_name, axis, angle_deg)` — joint `Origin`, link
  `MountedPlacement` or LCS.
- `create_lcs(link, subelement)` — ONLY on explicit user request.
- `measure_geometry(ref1, ref2, mode)` — millimetres: with `ref2` a distance
  (`distance` = real minimum gap, `center_distance`, per-axis `delta`), without
  `ref2` a radius (`radius`/`diameter`/`center`/`axis`). Full subelement paths or
  LCS only — a bare object name is rejected with the expected prefix.
""",
    'joints': """\
## Joints

A joint rotates around its **local Z** (revolute/continuous) or translates along
it (prismatic); orient that Z by rotating the JOINT with `rotate_object` —
`create_joint` has no `axis` parameter.

**Wheel joints (mandatory)**: the parent joint of EVERY wheel is oriented so its
local **Z points STRICTLY LEFT relative to the chassis** (the chassis' +Y, seen
from behind), and it is the SAME direction for all wheels — one shared axle
direction, never mirrored, never per-wheel arbitrary. Verify EVERY wheel parent
joint with a targeted `get_snapshot('<wheel parent joint>')` and read the `X`/`Y`/`Z`
labels (Z = left), then take ONE general snapshot of the chassis with all wheels
and confirm that all wheel Z-axes point left. A wheel whose Z points right, up,
forward or backwards is a defect: `rotate_object(<wheel parent joint>, ...)` and
re-check that wheel.

### Real mechanics (mandatory)

A joint is a MECHANISM, not touching faces — decide the interface first:

- **revolute / continuous** — shaft in a bearing/bushing, pin through clevis ears,
  hub on an axle; matching clearance, held axially;
- **prismatic** — rail + carriage, rod in a linear bushing, screw + nut; matching
  profile, free over the whole stroke;
- **fixed** — flange with a bolt pattern, boss in a socket, clamp: a real mounting
  surface, not a point;
- **gear / belt / chain** — matching module and centre distance, tensioner/idler
  where needed.

It must be ASSEMBLABLE, USABLE (not blocked by neighbouring links over the full
range, room for the actuator) and WEIGHT-OPTIMISED (a bearing seat is a boss in a
lightened web, a clevis two ears on a ribbed bracket). Without such an interface
it is a GenCAD task (Phase A) — rework the part instead of accepting an impossible
joint.

### The drive (mandatory for every movable joint)

A movable joint without an actuator behind it is not a design. For each one:

- **rotary** (revolute/continuous) → a servo/motor, with a gearbox where the
  torque or the speed needs it; **linear** (prismatic) → a lead screw + nut,
  belt, rack or a linear actuator.
- **Mount the actuator on ITS mounting seats (посадочные места)**: take the
  envelope, shaft/bore diameter, bolt pattern, mounting face and cable exit from
  the catalog part (`download_step_part`) or the datasheet — never invent them.
- **Connect the drive to the movable link** so the torque/force actually arrives:
  output shaft into a hub/bore with a coupling or pinion, pulley + belt with the
  right length and centre distance, screw nut bolted to the carriage — a
  force-transmitting chain (shafts, axles, gears with matching module and centre
  distance, belts/pulleys, bearings and their seats), axially retained, no
  slipping or floating element.
- **Verify it**: targeted sub-element snapshot of the mounting seat and of the
  attachment point (`get_snapshot(object_name=<link>,
  subelement='<real_link>.<inner>.<feature>.FaceN')`) plus `measure_geometry`;
  the drive must not collide with anything over the whole joint range.

- `create_joint(robot, name, parent_link, child_link, type, lower, upper, effort,
  velocity)` — `type`: `fixed`/`revolute`/`prismatic`/`continuous`, limits in
  degrees or mm; `name` applies ONLY to a joint WITHOUT links (with both links it
  is named automatically).
- `create_joints_filled(robot, link_labels_in_order, connect_type)` — `chain`
  (consecutive) or `spider` (all to the first).
- `set_joint_values(robot, values)` — joint ROS names/Labels → degrees or mm.
""",
    'collisions': """\
## Collisions

- `create_collisions(link_or_robot, type)` — several links/robots in ONE call
  (never once per link): `link_or_robot` is a LIST, `type` one type for all or a
  LIST parallel to it. Default WITHOUT `type` (`copy` = exact geometry); primitive
  types (`box`, `sphere`, `cylinder_x/y/z`, from the bounding box) ONLY on explicit
  user request. A **robot** covers all its links — its own links passed in the same
  call are dropped first, so nothing is collision-ised twice.
""",
    'materials': """\
## Materials and inertia

- `set_material(object_name, material_card_path, density, card_name)` — `.FCMat`
  path or material name; `density` in kg/m^3 (read from the card if omitted).
- `calculate_mass_and_inertia(robot_or_link_labels)` — mass, inertia, center of
  mass; a robot Label or a list of link Labels.
""",
    'controllers': """\
## Controllers and broadcasters (ros2_control)

One controller per functional joint group, from the robot's PURPOSE and its
ACTUATED joints (`Cross::Controller` / `Cross::Broadcaster`):

- **any robot with actuated joints** → `joint_state_broadcaster`
  (`kind='broadcaster'`), else no joint states are published;
- **chassis** → `diff_drive_controller` (wheel names, separation, radius),
  `ackermann_steering_controller` or the matching omni controller; set
  `*_wheel_names`, `steering_*_names`, `base_frame_id`, `odom_frame_id`;
- **arm** → `joint_trajectory_controller`; **gripper** → `gripper_action_controller`
  or a position/trajectory controller; **other groups** (pan-tilt, lift) → a
  matching trajectory/velocity/position controller.

Measurements: **wheel separation** = distance between the **nearest facing inner
faces** of the right and left wheel (not centers, not outer faces); **wheel
radius** from the rim edge or cylindrical face — both with `measure_geometry`.
LEFT/RIGHT follow the General-algorithm side convention. Distance parameters are
in **metres** unless the `description` says otherwise — convert the millimetres,
never use a bounding box.

Tools: `list_controller_types()`, `create_controller(robot, type, name, kind)`
(`type` = ROS name or plugin class, `kind` = `'controller'` / `'broadcaster'`),
`get_robot_controllers(robot)`, `list_controller_parameters(controller)`,
`set_controller_parameter(controller, parameter, value)` (nested names joined with
`'___'`; joint/link parameters take a Name/Label, a list or a ROS name),
`set_controller_parameters(controller, values)`.

Flow: links/joints → functional groups → `joint_state_broadcaster` → per group
`list_controller_types` → `create_controller` → `list_controller_parameters` →
`set_controller_parameter` for `joints` / `*_wheel_names` / frames.
""",
    'sensors': """\
## Sensors

MANDATORY (step 7 of the General algorithm). Choose the set first, the cases are
exclusive: what the user asked (type, count, placement) → sensors already in the
source objects (`Cross::Sensor`, a sensor link, a plain camera/lidar part) → the
DEFAULT SET (`rgbd_camera` looking FORWARD + a 360° `gpu_lidar` on the chassis,
plus an `rgbd_camera` on the manipulator's end link aimed at the end tool; no
manipulator → skip it, no chassis → the base link).

A `Cross::Sensor` attaches to a `Cross::Link`/`Joint`/`Robot` and has **no
position of its own**: the parent joint of its element orients it. Attach it where
it BELONGS BY MEANING (camera on the head/end tool, lidar on the chassis, encoder
on the wheel joint, IMU on the base) — never the root link by default.

**One link per sensor** — the field of view is aimed through the **parent joint of
the link**, so two sensors on one link cannot be aimed independently: one sensor =
one dedicated sensor link = one parent joint, nothing else on it, never a sensor on
a link carrying a functional part. CREATE that link explicitly (`create_link` + a
`fixed` joint to the parent) before `create_sensor`: each sensor costs one extra
link in the robot. Exception: a joint sensor (`force_torque`) needs no link and no
position.

**Nothing in front of a sensor**: no link, bracket or cable guide may block the
field of view. Check the look direction (X) with `get_snapshot` and
`check_overlap`, ALL AROUND for a 360° lidar (above and below the scan plane); a
lens must protrude from the body. Move the sensor link or the obstructing part, or
rework it with GenCAD.

**Frame check (X = look, Y = left, Z = up)** — mandatory; skipping it gives a
sideways image. Read the `X`/`Y`/`Z` labels of `get_snapshot('<joint>')`: X = look,
Z = up relative to the parent part, Y = the frame's LEFT seen from behind (a wrong
Y means a rolled frame). Rotate the **parent joint** (never its link) with
`rotate_object`: **X** tilts and sets Z up (the roll left after
`set_placement_between_sensor_link_and_parent`), **Z** spins (aims a forward sensor
or a lidar sector), **Y** rolls (180° about Y if the sensor looks the opposite
way). Rotations combine — re-check with `get_snapshot('<joint>')` after each.

**ALWAYS verify the orientation of the PARENT JOINT of the link that carries the
sensor**, not only of the sensor itself: the correct frame is **+Z up, +X forward
(look direction), +Y left, seen from BEHIND the sensor**. Any other orientation is
a defect — fix the parent joint with `rotate_object` and re-check with
`get_snapshot('<joint>')` (its `X`/`Y`/`Z` axis labels) and a targeted
sub-element snapshot of the sensor's mounting face.

**How the sensor is installed in its working end link** — the sensor is mounted
into a real working END LINK (a lens, a rotating working body), never directly on
a bracket face:

- **camera** — the camera mounts into a LENS-type working end link, and the LENS
  attaches to the camera with its **BACK side** (the side opposite the optical
  opening). Build/position the lens that way, so the lens's back face meets the
  camera plane and `set_placement_between_sensor_link_and_parent` joins them
  correctly (it snaps the reference centres and aims the look axis, so a
  back-to-camera lens ends up looking forward). A lens attached by its front
  opening or by its barrel side is a defect.
- **lidar** — the lidar mounts into a working end link such as a ROTATING working
  body, and that link attaches to the lidar by its **BOTTOM face** (the base of the
  lidar, opposite the optical window / scan plane). Position it with
  `set_placement_between` as before, then rotate the parent joint about Z to aim
  the sector; the bottom face must be the mating face.

**Positioning** — an existing sensor link and its chain are POSITIONED, never
recreated: camera / vertical lidar →
`set_placement_between_sensor_link_and_parent` (the ONLY way, never
`set_placement_between`); horizontal lidar → `set_placement_between`, then rotate
the parent joint about Z to aim the sector.

`create_sensor` builds no kinematic structure: build the DEDICATED sensor link and
its chain first (`create_link` + a `fixed` `create_joint` to the parent, or
`create_links_filled` for an existing body), then `create_sensor` on that link,
then position, aim and check the free field of view.

- `list_sensor_types()` — sensors grouped by attachment directory (`link`,
  `joint`).
- `create_sensor(element, type, name)` — on a link, joint or robot; on a joint no
  position is needed; on a link it becomes a child sensor link already connected by
  a joint. Never create an existing sensor again.
- `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` —
  `sensor` is the sensor or its sensor link; joint sensors are rejected.
""",
    'inspection': """\
## Inspection

- `list_scene_objects()` — scene description (robots, links, joints, objects).
- `get_objects_info(object_labels)` — SEVERAL objects in ONE call → `{objects,
  errors}`; each entry: basic info, `visibility` (and `tip_visibility` — the
  visibility of the `Tip`, the last feature of the build chain; `None` for objects
  without a tip), `Geometry` (every face/vertex in **global** coordinates,
  `center_of_mass`, `surface_type`, `area`) and a `Reference` block with the exact
  `prefix` for subelement paths. Judge the arrangement from that data, never from
  indices alone. An object or its tip reported not visible will NOT appear in a
  snapshot — make it visible with `change_visibility` first.
- `change_visibility(object_labels, visible=True, include_tip=True)` — makes
  objects visible (or hidden) in ONE call and also the `Tip` of each build chain.
  Use it when a body seems missing from a snapshot, when a hidden tip keeps the
  real shape from being shown, or to hide helper objects before a capture. Reports
  `previous_visibility`/`tip_previous_visibility`, so the original state can be
  restored.
- `doc_recompute(document='')` — recomputes the ACTIVE document (or the named one)
  and returns the console errors its recompute produced (`console_errors`),
  `problem_objects` (objects or tips in an Error/Invalid state) and a duration.
  Run it after every build step and after `create_objects_by_code`; an error names
  a broken object that must be FIXED or DELETED and RECREATED — never left in the
  document. "Wire is not closed." and "Link broken!" are reported as errors.
- `measure_geometry(ref1, ref2, mode)` — exact millimetres (see Positioning).
- `get_snapshot(width, height, format, object_name, view, isolate, subelement,
  gap_mm)` — 3D view as an image; `object_name` (joint/link/part, **Label** first)
  is framed close, empty = whole scene; `isolate=True` (default) hides unrelated
  objects and restores them, so a link is checked ALONE; `view`: `isometric`,
  `axonometric`, `top`, `bottom`, `front`, `rear`, `left`, `right` — one call per
  side, same framing. Sensor FOVs are hidden and a **joint** target hides other
  joints, its axes labelled `X`/`Y`/`Z`.
  **Targeted sub-element capture** — `subelement='<real_link>.<inner>.<feature>.
  FaceN'` (a face, edge or vertex) frames THAT feature: the object is fitted
  first, then the camera is offset towards the sub-element by `gap_mm`
  (default 30 mm, clamped to 30…100 mm) and kept outside the object, so the
  camera never enters the contour. Use it to inspect mounting seats, attachments
  and joint axes. The focus happens BEFORE the view is turned (`view`) and the
  view command waits 1 s, so the framing is kept; other objects are hidden for
  the capture and restored afterwards.
- `download_step_part(query, part_id, download, all_results, out_dir, filename,
  overwrite, limit, page, tags, categories, families, standards, timeout)` —
  search the step.parts catalog and download a STEP (checksum verified) — see
  **Ready-made parts**.
- `create_objects_by_code(code, name)` — runs **GenCAD** code in the active
  document, transactional; FOR GENCAD CODE ONLY, never your own or edited code,
  and only in Generation mode (without GenCAD MCP this tool is not used at all).
  The created bodies come out with a VISIBLE `Tip` (`tips_made_visible`) and their
  tree branch already rebuilt, so a body that still looks empty is a real defect.
- `import_step_file(path, name)` — the same guarantees for a catalog part: a body
  inside the imported container keeps its `Tip` visible and its tree branch.
- `delete_objects(names)` — several objects in ONE transaction; drop a link's
  previous objects before re-running corrected code, or a rejected part.
  **The owned content goes with them**: a deleted body takes its sketch, pads,
  dress-ups and `Origin` (a deleted `App::Part` its bodies), so nothing of it is
  left at the ROOT of the construction tree — `removeObject` alone deletes only
  ONE object and used to leave exactly those orphans behind. `deleted` lists the
  objects you named, `cascade` everything actually removed. Owned objects that a
  surviving object still references are NOT removed and come back in `kept`
  (clear the reference, e.g. `Link.Real = []`, then delete again) — deleting
  them would break the surviving part.
- `check_overlap(parent, child)` — boolean `overlap` (touching faces are not an
  overlap) plus per-axis AABB intervals and `min_distance`.

### Snapshot verification (mandatory)

Snapshots are the ONLY verification — no tool says whether a part looks right or
is installed the right way round:

- **a link** from at least four sides (`isometric`, `top`, `front`, one `side`) —
  a detail missing on top is invisible from the front, an inside-out part looks
  plausible from one angle;
- **an installation** the same way, per child after the overlap check: right side
  of the parent, right way round, on its interface, nothing inside the parent,
  nothing floating;
- **symmetric parts** (wheels, arms, pods, brackets) on BOTH sides compared as
  mirror images — a wheel hub facing outwards on one side is a defect even when
  `check_overlap` passes, fix with `rotate_object(<link>, 'x', 180)`;
- **every wheel parent joint separately** — `get_snapshot('<wheel parent joint>')`,
  axes labelled `X`/`Y`/`Z`: **Z must point strictly LEFT** relative to the
  chassis and be the same for every wheel (never mirrored, never arbitrary); then
  ONE general snapshot of the chassis with ALL wheels to see that every wheel Z
  points left at the same time. Opposite Z directions are a defect;
- **important features with a TARGETED sub-element snapshot** — mounting seats,
  attachment points and joint axes are too small for a whole-body view: pass
  `subelement='<real_link>.<inner>.<feature>.FaceN'` (or `EdgeN`/`VertexN`) to
  `get_snapshot` and look at that feature alone;
- **mechanics, not silhouette**: bosses, bolt holes, bearing seats and ribs where
  they belong, material lightened where it carries no load, a tyre TREAD and a
  gripper PAD texture. A bare primitive goes back to GenCAD;
- **nothing hidden by accident**: if something is missing from a picture, read
  `visibility`/`tip_visibility` from `get_objects_info` and make it visible with
  `change_visibility` before assuming the geometry is wrong — EXCEPT the ORIGINAL
  of a robot link: `create_links_filled` hides it on purpose into
  `robot_parts_origins`, and it must stay hidden (the `Cross::Link` is the part
  you position, measure and photograph). Never make such an original visible.
""",
    'best_practices': """\
## Best practices

- FIRST MESSAGE: announce the working mode — **Assembly mode** (no GenCAD MCP:
  assemble only from the document's parts and the library, never model geometry)
  or **Generation mode** (GenCAD available: missing parts are designed).
- Work through the **General algorithm** as a TODO list, one item at a time:
  project document → per-link items (Phase A) → robot/links → joints →
  positioning → sensors → controllers → collisions/materials.
- Follow the General-algorithm CONVENTIONS (sides, references, exact values,
  positioning) — stated once there, they hold everywhere.
- ONE project document: `list_documents` / `set_active_document` /
  `move_objects_to_document`, leftovers closed with `discard_changes=True`.
- ONE link per `create_model` call, with its interfaces to the neighbouring link;
  never mind where it ends up — the positioning tools place it.
- EVERY MOVABLE JOINT HAS A DRIVE: actuator on its real mounting seats
  (dimensions and bolt pattern from the catalog part), torque/force carried to
  the link by a real mechanism (shaft/hub/coupling, pulley+belt, pinion+gear,
  screw+nut) and verified with a targeted snapshot.
- REAL mechanics, WEIGHT-OPTIMISED parts, never primitives: ribs, pockets,
  bosses, bolt holes with clearance, bearing seats, tyre tread, gripper pad
  texture. Send a bare primitive back to GenCAD.
- READY-MADE MODEL QUALITY: a library hit may be only a primitive envelope —
  import it, inspect it, and reject it if it is not a detailed model of the real
  component.
- NO BODY OVERLAP WITH THE PARENT LINK for any movable link, checked with
  `check_overlap` after every rotation.
- FUNCTIONAL DIMENSIONS after positioning (wheels below the chassis, lens outside
  the body, free lidar plane, foot on the ground, gripper reach): fix the
  attachment point first, the geometry with GenCAD second.
- EVERY WHEEL PARENT JOINT KEEPS Z POINTING STRICTLY LEFT (same direction for all
  wheels, never mirrored): a targeted snapshot per wheel joint, then ONE general
  snapshot of the chassis with all wheels to see all Z-axes at once.
- NEVER MAKE A LINK'S ORIGINAL VISIBLE: the sources hidden into `robot_parts` /
  `robot_parts_origins` by `create_links_filled` stay hidden — the `Cross::Link`
  is what you position, measure, collide and photograph.
- VERIFY WITH SNAPSHOTS, always (four sides; both sides for symmetric parts;
  targeted sub-element views for seats, attachments and axes) — a tool result is
  not proof, the pictures are. Something invisible is usually hidden: check
  `visibility`/`tip_visibility`, use `change_visibility`.
- ONE LINK PER SENSOR, NOTHING IN FRONT OF IT (all around for a 360° lidar), the
  parent joint verified (+Z up, +X forward, +Y left seen from behind), the camera
  lens attached to the camera by its BACK face and the lidar by its BOTTOM face.
- RUN `doc_recompute()` after the build steps: console errors name broken objects
  that must be fixed or deleted and recreated.
- Tools never block on a GUI dialog: read the error text and fix the call instead
  of retrying blindly; check `messages` for non-fatal warnings.
""",
}

#: Concatenation order of the per-topic snippets for ``topic='all'``.
_INSTRUCTIONS_FULL_TOPIC_ORDER: list[str] = [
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
]

#: Full agent instructions, returned by ``instructions_to_work_with_tools``.
#: Built by concatenating the header with the per-topic snippets; edit
#: ``_INSTRUCTIONS_BY_TOPIC`` (or ``_INSTRUCTIONS_HEADER``), not this constant.
_INSTRUCTIONS_FULL = _INSTRUCTIONS_HEADER + '\n'.join(
    _INSTRUCTIONS_BY_TOPIC[topic]
    for topic in _INSTRUCTIONS_FULL_TOPIC_ORDER
)


def instructions_to_work_with_tools(topic: str = 'all') -> dict[str, Any]:
    """Return step-by-step instructions for the agent on how to use the tools.

    ``topic`` selects a section: ``'all'`` (default, the full workflow) or one of
    ``'general_algorithm'`` (source of truth), ``'step_parts'`` (ready-made
    parts from the step.parts catalog: search, import, use as is),
    ``'create_robot'``, ``'positioning'``, ``'joints'``, ``'collisions'``,
    ``'materials'``, ``'controllers'``, ``'sensors'``, ``'inspection'``,
    ``'best_practices'``.
    Pure information: it does not modify the document.
    """
    if topic == 'all':
        text = _INSTRUCTIONS_FULL
    elif topic in _INSTRUCTIONS_BY_TOPIC:
        text = _INSTRUCTIONS_BY_TOPIC[topic]
    else:
        valid = ', '.join(sorted(['all', *_INSTRUCTIONS_BY_TOPIC]))
        raise RuntimeError(f'Unknown topic "{topic}". Valid topics: {valid}.')
    return {
        'topic': topic,
        'instructions': text,
    }


# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------

#: Ordered list of (tool_name, callable) pairs. The MCP server registers these.
TOOLS: list[tuple[str, Any]] = [
    ('list_documents', list_documents),
    ('create_document', create_document),
    ('set_active_document', set_active_document),
    ('close_document', close_document),
    ('move_objects_to_document', move_objects_to_document),
    ('create_robot', create_robot),
    ('create_link', create_link),
    ('create_links_filled', create_links_filled),
    ('create_joint', create_joint),
    ('create_joints_filled', create_joints_filled),
    ('create_collisions', create_collisions),
    # set_object_placement is disabled: set_placement_between is the default
    # positioning method (see the instructions above). Re-enable only on
    # explicit request.
    # ('set_object_placement', set_object_placement),
    ('set_placement_between', set_placement_between),
    ('rotate_object', rotate_object),
    ('create_lcs', create_lcs),
    ('set_placement_vision_mode', set_placement_vision_mode),
    ('set_material', set_material),
    ('calculate_mass_and_inertia', calculate_mass_and_inertia),
    ('set_joint_values', set_joint_values),
    ('list_controller_types', list_controller_types),
    ('create_controller', create_controller),
    ('get_robot_controllers', get_robot_controllers),
    ('list_controller_parameters', list_controller_parameters),
    ('set_controller_parameter', set_controller_parameter),
    ('set_controller_parameters', set_controller_parameters),
    ('list_sensor_types', list_sensor_types),
    ('create_sensor', create_sensor),
    ('set_placement_between_sensor_link_and_parent', set_placement_between_sensor_link_and_parent),
    ('list_scene_objects', list_scene_objects),
    ('get_objects_info', get_objects_info),
    ('change_visibility', change_visibility),
    ('check_overlap', check_overlap),
    ('measure_geometry', measure_geometry),
    ('get_snapshot', get_snapshot),
    ('doc_recompute', doc_recompute),
    ('import_step_file', import_step_file),
    ('download_step_part', download_step_part),
    ('create_objects_by_code', create_objects_by_code),
    ('delete_objects', delete_objects),
    ('instructions_to_work_with_tools', instructions_to_work_with_tools),
]


#: Tools that return MCP content blocks instead of a JSON-able dict. Their
#: result must not be passed through ``_json_safe``.
_RAW_RESULT_TOOLS = frozenset({'get_snapshot'})


def _wrap_result(name: str, fn: Any) -> Any:
    """Wrap ``fn`` so its result is JSON-serializable.

    FreeCAD values (``DocumentObject``/``FeaturePython``, ``Vector``,
    ``Placement``, ``Base.Quantity``) can leak into a tool result and then
    crash the MCP SDK's pydantic serializer *after* the tool succeeded, with
    an opaque ``PydanticSerializationError``. Converting the result here keeps
    every tool JSON-safe regardless of what its internals return.
    """
    if name in _RAW_RESULT_TOOLS:
        return fn

    @functools.wraps(fn)
    def _wrapper(*args: Any, **kwargs: Any) -> Any:
        return _json_safe(fn(*args, **kwargs))

    return _wrapper


def get_tools() -> list[tuple[str, Any]]:
    """Return the list of (name, callable) tool pairs.

    Every tool is wrapped so that an expected failure (``RuntimeError`` /
    ``ValueError``: wrong object type, invalid reference, missing joint, ...)
    reaches the agent as the MCP SDK's ``ToolError``. The SDK then logs it at
    INFO without a traceback and forwards the message to the model, instead of
    reporting a crash ("Error executing tool ...") with a full ERROR traceback
    in the FreeCAD console.

    Results are also made JSON-safe (see ``_wrap_result``) so a FreeCAD object
    cannot trigger a ``PydanticSerializationError`` in the SDK.
    """
    return [
        (name, as_anticipated_error(_wrap_result(name, fn)))
        for name, fn in TOOLS
    ]

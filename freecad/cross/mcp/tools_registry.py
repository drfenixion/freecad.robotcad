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
import re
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
    """Create a document and make it active. Create the project document first."""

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
    """List open documents; ``active`` names the active one."""

    def _impl() -> dict[str, Any]:
        active = fc.activeDocument()
        return {
            'active': getattr(active, 'Name', '') if active is not None else '',
            'documents': [_document_summary(doc) for doc in _open_documents()],
        }

    return run_on_main_thread(_impl)


def set_active_document(name: str) -> dict[str, Any]:
    """Make document ``name`` active; every other tool uses the active document."""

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
    """Close a temporary document, deleting its content; ``discard_changes`` confirms."""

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
    """Move objects and their children into another document, repairing broken parts."""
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
    """Create an empty Cross::Robot container."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        with _transaction(doc, 'MCP: create robot'):
            robot = make_robot(name, doc)
        return _obj_basic_info(robot)

    return run_on_main_thread(_impl)


def create_link(robot: str, name: str = 'Link', add_to_robot: bool = True) -> dict[str, Any]:
    """Create a Cross::Link and optionally add it to a robot."""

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
    """Create Cross::Links with Real/Visual from existing objects; sources get hidden."""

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
    """Create a Cross::Joint between two links with type and limits; place it in their contact zone."""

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
    """Create joints between links: chain = consecutive, spider = all to the hub; each in its links' contact zone."""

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
    """Create a collision for one link or robot; internal helper of ``create_collisions``."""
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
    """Create collision shapes for links/robots in one call; default ``copy`` geometry."""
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
    """Set Placement of a joint, link, LCS or part; disabled — use ``set_placement_between``."""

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


#: Tolerance (mm) for matching a face vertex to the object's own vertex.
_VERTEX_MATCH_TOL = 1e-6


def _vertex_name_index(shape: Any) -> dict[int, str]:
    """Map the ``hashCode`` of every vertex of ``shape`` to its object name.

    The name is the one the vertex carries INSIDE the object (``Vertex60``) -
    the name a subelement reference must use - and NOT its position in a face's
    own ``Vertexes`` list (``Vertex2`` of ``Face23``). The OCC hash code
    identifies the topological vertex exactly, so a vertex read from a face and
    the same vertex of the whole shape always agree on it, with no tolerance.
    """
    index: dict[int, str] = {}
    for number, vertex in enumerate(getattr(shape, 'Vertexes', []) or [], 1):
        try:
            index[vertex.hashCode()] = f'Vertex{number}'
        except Exception:  # noqa: BLE001 - no hash code on this build.
            continue
    return index


def _object_vertex_name(
    vertex: Any,
    shape: Any,
    name_index: Optional[dict[int, str]] = None,
) -> Optional[str]:
    """Return the name ``vertex`` carries inside ``shape`` (``Vertex60``).

    ``vertex`` is a vertex of a face (``face.Vertexes``), whose own index is
    local to that face. Its topological identity is looked up among the
    vertices of the whole object, so the returned name is the one a subelement
    reference (``<prefix>.Vertex60``) really resolves. ``None`` when the vertex
    cannot be matched.
    """
    if name_index is None:
        name_index = _vertex_name_index(shape)
    try:
        name = name_index.get(vertex.hashCode())
    except Exception:  # noqa: BLE001
        name = None
    if name is not None:
        return name
    # Fall back to an identity/position search: the hash code is missing or the
    # vertex belongs to another (copied) shape.
    try:
        point = vertex.Point
    except Exception:  # noqa: BLE001
        return None
    for number, candidate in enumerate(
        getattr(shape, 'Vertexes', []) or [], 1,
    ):
        try:
            if candidate.isSame(vertex):
                return f'Vertex{number}'
        except Exception:  # noqa: BLE001
            pass
        try:
            other = candidate.Point
        except Exception:  # noqa: BLE001
            continue
        if (
            abs(other.x - point.x) <= _VERTEX_MATCH_TOL
            and abs(other.y - point.y) <= _VERTEX_MATCH_TOL
            and abs(other.z - point.z) <= _VERTEX_MATCH_TOL
        ):
            return f'Vertex{number}'
    return None


def _face_name(shape: Any, face: Any) -> tuple[int, bool]:
    """Return the ``(index, verified)`` of ``face`` inside ``shape``.

    ``index`` is the 1-based position that makes ``Face<index>`` address
    ``face``. FreeCAD is asked to resolve the name (``getElement``) and the
    result is compared with the face itself, so the reported name is always the
    one a subelement reference resolves - also when the document numbers the
    faces in an order other than ``shape.Faces``. ``verified`` is ``False``
    when no name could be confirmed.
    """
    position = 0
    for number, candidate in enumerate(getattr(shape, 'Faces', []) or [], 1):
        try:
            if candidate.isSame(face):
                position = number
                break
        except Exception:  # noqa: BLE001
            continue
    if not position:
        return 0, False
    try:
        resolved = shape.getElement(f'Face{position}')
    except Exception:  # noqa: BLE001 - out-of-range or unsupported name.
        resolved = None
    if resolved is None:
        return position, False
    try:
        return position, bool(resolved.isSame(face))
    except Exception:  # noqa: BLE001
        return position, False


def _canonical_object_name(doc: fc.Document, name: str) -> str:
    """Return the internal ``Name`` of an object given by ``Name`` or ``Label``."""
    obj = doc.getObject(name)
    if obj is not None:
        return obj.Name
    matches = doc.getObjectsByLabel(name)
    if len(matches) == 1:
        return matches[0].Name
    return name


def _linked_target(obj: fc.DocumentObject) -> Optional[fc.DocumentObject]:
    """Return the ORIGINAL object an ``App::Link`` points to (or None).

    ``LinkedObject`` is the object the link was created from — the source the
    link re-draws at its own placement. It is NOT part of the link's own tree:
    a reference that names it leaves the link and addresses the source, which is
    shared by every link filled from it and sits where IT was built.
    """
    linked = getattr(obj, 'LinkedObject', None)
    if isinstance(linked, (list, tuple)):
        linked = linked[0] if linked else None
    return linked


def _real_link_wrapper(real_link: fc.DocumentObject) -> Optional[fc.DocumentObject]:
    """Return the object the Real ``App::Link`` points to (or None)."""
    return _linked_target(real_link)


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


def _plain_subelement_geometry(
    doc: fc.Document,
    ref: str,
) -> Optional[dict[str, Any]]:
    """Resolve a subelement path against ORDINARY document objects.

    This is the ``only_robot_link=False`` counterpart of
    ``_select_link_subelement``: the first segment is an ordinary object of the
    document (a ``Part::Feature``, a ``PartDesign::Body``, an ``App::Part``, a
    robot link ``l_...`` or its ``real_l_...`` element) and the geometry is read
    straight from it, WITHOUT going through the Real element of a robot link.

    A container (``App::Part``, ``App::Link``) is allowed here: it owns an
    aggregated ``Shape``, so ``Face14`` of an ``App::Part`` is a real face — the
    exact element the GUI lets the user preselect.

    Return ``None`` when the first segment does not name an object of ``doc``
    (the reference then belongs to the Real element of a robot link and is
    resolved by ``_select_link_subelement``).
    """
    parts = [p for p in ref.split('.') if p]
    if len(parts) < 2:
        return None
    obj = doc.getObject(_canonical_object_name(doc, parts[0]))
    if obj is None:
        return None
    token = parts[-1]
    kind = _subelement_kind(token)
    if not kind:
        raise RuntimeError(
            f'"{ref}" does not end with a subelement: the path must finish '
            f'with "FaceN", "EdgeN" or "VertexN" (got "{token}").',
        )
    # Let FreeCAD resolve the FULL path first: it is the only resolver that
    # knows how a sub-element name maps through an ``App::Link`` (the link
    # renumbers the faces of the linked shape). Indexing ``obj.Shape.Faces``
    # directly would silently land on the WRONG face for a link — the framed
    # element and the highlighted one would then be different faces.
    sub_path = '.'.join(parts[1:])
    try:
        raw = obj.getSubObject(sub_path)
    except Exception:  # noqa: BLE001
        raw = None
    resolved_by_subelement_path = raw is not None and not _is_null_shape(raw)
    if not resolved_by_subelement_path:
        raw = None
        # The segments after the named object: the longest prefix that
        # resolves to a real shape wins (a container and a link both resolve
        # their children).
        sub_shape = None
        for end in range(len(parts) - 1, 0, -1):
            path = '.'.join(parts[1:end])
            if not path:
                break
            try:
                candidate = obj.getSubObject(path)
            except Exception:  # noqa: BLE001
                candidate = None
            if candidate is not None and not _is_null_shape(candidate):
                sub_shape = candidate
                break
        if sub_shape is None:
            # The object's own aggregated shape: this is what makes a face of
            # a container (the GUI preselection target) readable.
            sub_shape = getattr(obj, 'Shape', None)
        if sub_shape is None:
            raise RuntimeError(
                f'"{ref}": "{obj.Name}" ({obj.TypeId}) has no shape to read '
                f'"{token}" from.',
            )
        collection = {
            'Face': 'Faces', 'Edge': 'Edges', 'Vertex': 'Vertices',
        }[kind]
        items = list(getattr(sub_shape, collection, []) or [])
        index = int(token[len(kind):])
        if index < 1 or index > len(items):
            raise RuntimeError(
                f'"{ref}": "{obj.Name}" ({obj.TypeId}) has {len(items)} '
                f'{kind.lower()}{"" if len(items) == 1 else "s"}, so {token} '
                'does not exist.',
            )
        raw = items[index - 1]
    # ``getSubObject`` applies the object's own placement (and its ancestors),
    # so the element it returns is already global; a shape indexed directly
    # from ``obj.Shape`` still needs the ancestor transform, the same
    # convention as ``_placed_subelement_shape``.
    placed = raw
    if not resolved_by_subelement_path:
        placed = _placed_subelement_shape(obj, raw)
    return {
        'object': obj.Name,
        'subelement': '.'.join(parts[1:]),
        'kind': kind,
        'shape': placed,
        'raw_shape': raw,
        'placement': _ancestor_placement(obj),
        'point': None,
    }


def _is_null_shape(shape: Any) -> bool:
    """Return True when ``shape`` is empty or unreadable."""
    try:
        return bool(shape.isNull())
    except Exception:  # noqa: BLE001
        return True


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


def _owns_geometry(obj: Optional[fc.DocumentObject]) -> bool:
    """Return True when ``obj`` itself carries faces (a leaf shape object)."""
    if obj is None or not hasattr(obj, 'Shape'):
        return False
    # Containers only group the geometry of their children: a face of a
    # container is not a shape object a reference may end on.
    for type_id in (
        'App::Part',
        'App::Link',
        'App::Line',
        'App::Point',
        'App::Plane',
        'App::Origin',
        'PartDesign::Body',
    ):
        if obj.isDerivedFrom(type_id):
            return False
    try:
        shape = obj.Shape
    except Exception:  # noqa: BLE001
        return False
    try:
        return not shape.isNull() and bool(shape.Faces)
    except Exception:  # noqa: BLE001
        return False


def _first_geometry_leaf(doc: fc.Document, real_link: fc.DocumentObject) -> str:
    """Return the Name of the first geometry-bearing object of a Real tree."""
    names = _real_tree_names(real_link)
    for obj in doc.Objects:
        if obj is real_link or obj.Name not in names:
            continue
        if _owns_geometry(obj):
            return obj.Name
    return ''


def _source_object_hop(doc: fc.Document, ref: str) -> str:
    """Return a description of the first hop into the ORIGINAL object, or ``''``.

    A reference must stay ON the link: each segment names a child of the tree the
    link draws, never the object the link was created from (``LinkedObject``).
    ``RS002 -> RS02`` is such a hop — ``RS02`` is the source ``App::Part`` of the
    link ``RS002``, shared by every link filled from it and sitting at its own
    placement, so naming it addresses the original geometry instead of the link.
    """
    parts = [part for part in (ref or '').split('.') if part]
    for index in range(len(parts) - 2):
        current = doc.getObject(_canonical_object_name(doc, parts[index]))
        following = doc.getObject(_canonical_object_name(doc, parts[index + 1]))
        if current is None or following is None:
            continue
        linked = _linked_target(current)
        if linked is not None and (
            linked is following or linked.Name == following.Name
        ):
            return (
                f'"{following.Name}" is the object the link "{current.Name}" '
                'points to (its LinkedObject), i.e. the ORIGINAL object and not '
                "part of the link's own tree"
            )
    return ''


def _real_tree_example_path(
    real_link: fc.DocumentObject,
    ref: str = '',
) -> str:
    """Return a working path to a LEAF face of ``real_link``, or ``''``.

    The caller's OWN prefix is kept, every hop into the ORIGINAL object is
    dropped, and a geometry-bearing leaf is appended when the path ended on a
    container. That is the smallest correction of the reference that was just
    rejected: the levels the caller spelled out are reused verbatim (a path that
    skips a level addresses a DIFFERENT element), but a segment naming the object
    the link points to is never carried over — that is exactly the mistake being
    reported.
    """
    doc = getattr(real_link, 'Document', None)
    if doc is None:
        return ''
    parts = [part for part in (ref or '').split('.') if part]
    tree = _real_tree_names(real_link)
    kept: list[str] = [real_link.Name]
    previous: fc.DocumentObject = real_link
    for part in parts[1:-1]:
        obj = doc.getObject(_canonical_object_name(doc, part))
        if obj is None or obj is real_link or obj.Name in kept:
            continue
        if obj.Name not in tree:
            continue
        linked = _linked_target(previous)
        if linked is not None and (linked is obj or linked.Name == obj.Name):
            continue  # A hop into the ORIGINAL object: never a valid level.
        kept.append(obj.Name)
        previous = obj
    tail = doc.getObject(kept[-1]) if len(kept) > 1 else None
    if _owns_geometry(tail):
        return f'{".".join(kept)}.Face1'
    leaf = _first_geometry_leaf(doc, real_link)
    if not leaf:
        return ''
    return f'{".".join(kept)}.{leaf}.Face1'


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


def _select_link_subelement(
    doc: fc.Document, ref: str, strict: bool = False,
) -> dict[str, str]:
    """Select a subelement on the Real element of a robot link.

    ``ref`` is a subelement path in the form
    ``<real_link>.<inner_link_name>.<feature>.<subelement>`` (e.g.
    ``real_l_chassis001_.chassis001.Box.Face3``) where ``<real_link>`` is the
    Real element link (``real_l_...``) of a robot link, ``<inner_link_name>``
    is the **Name of the App::Link inside the Real element** (e.g.
    ``chassis001``, ``wheel001``) — NOT the name of the source body the link
    was filled from (e.g. ``chassis``, ``wheel``) — and the subelement is a
    face, edge, circle or vertex of the link's ``Real`` element. The path is
    tolerant about ``Name``/``Label`` mixups, but it must be COMPLETE: every
    object from the Real element link down to the shape is written out, because
    a link renumbers the sub-elements of the shape it links — a shortened path
    (e.g. ``real_l_..._.Face14``) addresses ANOTHER face of the part. The robot
    link itself (``l_...``) is accepted as a SYNONYM of its Real element link:
    ``l_wheel001.Cylinder.Face3`` is read as
    ``real_l_wheel001_.Cylinder.Face3``, because that is the same geometry seen
    where the link actually sits.

    ``strict`` decides which FIRST segments are accepted:

    - ``False`` (the positioning tools) — the robot link (``l_...``), its Real
      element (``real_l_...``) or any object INSIDE the Real tree (the wrapper
      ``App::Part``, a body, a feature). A bare ``<feature>.FaceN`` still
      resolves, because the caller is asking about a specific piece of geometry
      and the tool only needs the one link that owns it.
    - ``True`` (``only_robot_link=True``) — ONLY the robot link or its Real
      element link. An object inside the tree is REFUSED even though it belongs
      to a link: every link filled from the same source body shares those very
      objects, so a bare ``<feature>.FaceN`` names geometry shared by all of
      them and never says WHICH link the caller means.

    In addition, a strict path must STAY ON the link: no level may be the object
    a link was created from (its ``LinkedObject``). ``RS002 -> RS02`` is such a
    hop — ``RS02`` is the original ``App::Part`` the link ``RS002`` points to,
    shared by every link filled from it and sitting at its own placement — so a
    path through it addresses the source geometry instead of the link
    (``real_l_RS001_.RS002.RS02.Part__Feature.Face1`` is refused,
    ``real_l_RS001_.RS002.Part__Feature.Face1`` is the link's own path).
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
    # A robot link (l_...) names the SAME geometry as its Real element, so the
    # prefix is REWRITTEN instead of refused: only the Real element link carries
    # the link's own placement, and that is the geometry a strict reference
    # (``only_robot_link``) has to read.
    if _is_robot_link_name(doc, parts[0]):
        try:
            robot_link = _resolve_link(parts[0])
            real_element = _find_link_real_element(robot_link)
        except RuntimeError as error:
            raise RuntimeError(
                f'"{ref}" starts with the robot link "{parts[0]}", but that '
                f'link exposes no Real element to address ({error})',
            ) from error
        parts = [real_element.Name, *parts[1:]]
        ref = '.'.join(parts)
    link_obj = None
    real_link = None
    # The first part must be the Real element link (real_l_...) or the robot
    # link itself (l_..., rewritten above). An object INSIDE the Real tree is
    # deliberately NOT accepted: it is shared by every link filled from the same
    # source body, so the caller would never learn which link a bare
    # "<feature>.FaceN" belongs to.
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
    if link_obj is None or real_link is None:
        if strict:
            raise RuntimeError(
                f'"{ref}" is not a valid reference: "{parts[0]}" is neither a '
                'robot link ("l_...") nor the Real element link of one '
                '("real_l_..."). A strict reference must START at the link, '
                'because every link filled from the same source body shares the '
                'objects inside it - a bare "<feature>.FaceN" would not say '
                'which link it means. Write '
                '"<link or real_link>.<inner_link_name>.<feature>.<subelement>" '
                '(e.g. "l_chassis001.chassis001.Box.Face3" or '
                '"real_l_chassis001_.chassis001.Box.Face3").'
            )
        link_obj, real_link = _find_link_by_real_tree(doc, parts[0])
    if link_obj is None or real_link is None:
        raise RuntimeError(
            f'"{ref}" is not a valid reference: "{parts[0]}" is not the Real '
            'element link of any robot link. Use '
            '"<real_link>.<inner_link_name>.<feature>.<subelement>" (e.g. '
            '"real_l_chassis001_.chassis001.Box.Face3") or an LCS name.'
        )
    if strict:
        # STRICT: the path must STAY on the link. A segment naming the object a
        # link was created from (``RS002 -> RS02``) is a hop into the ORIGINAL
        # geometry, not a level of the link's tree, so it is refused even though
        # FreeCAD could resolve through it: it would read the source part at the
        # source placement instead of the link at the link placement.
        hop = _source_object_hop(doc, ref)
        if hop:
            example = _real_tree_example_path(real_link, ref)
            raise RuntimeError(
                f'Cannot use "{ref}" as a strict reference on the Real element '
                f'of link "{link_obj.Name}": {hop}. A strict path '
                '(only_robot_link=true) must stay ON the link: every level names '
                'a child of the tree the link draws, never the object the link '
                'points to. That source object is shared by every link filled '
                'from it and sits at its own placement, so going through it '
                'addresses the ORIGINAL geometry instead of the link. Drop that '
                'level and write the path as '
                + (f'"{example}".' if example else 'the link tree alone.')
            )
    candidates = _subelement_path_candidates(doc, real_link, ref, link_obj)
    reasons: list[str] = []
    for candidate in candidates:
        if strict:
            # A candidate that repairs the reference by inserting the original
            # object of a link (the ``<wrapper>`` level is exactly that: it is
            # the ``LinkedObject`` of the Real link) must not be used: it would
            # read the SOURCE part at the source placement and the caller would
            # never learn that the reference left the link.
            hop = _source_object_hop(doc, candidate)
            if hop:
                reasons.append(
                    f'{candidate}: it leaves the link - {hop}',
                )
                continue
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
    # A CONCRETE example from the real tree (every intermediate level written
    # out): an example that skips a level would send the caller to a path that
    # cannot resolve, which is exactly the mistake that landed here.
    example = _real_tree_example_path(real_link, ref)
    if not example:
        example = (
            f'{real_link.Name}.{inner_name or wrapper_name}.<shape_object>.Face1'
        )
    raise RuntimeError(
        f'Cannot use "{ref}" as a positioning reference on the Real element '
        f'of link "{link_obj.Name}": no candidate resolves to a real face, '
        'edge or vertex. A face, edge or vertex belongs to a SHAPE object, so '
        'the path must reach the shape and end with its subelement - a '
        'container has none, and naming one (e.g. "...Face53" right after a '
        'container) can never work. Every level between the link and the shape '
        f'must be written out; use e.g. "{example}". {leaves}. '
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


#: Short, flat-tree example of a working positioning reference.
_PLACEMENT_PATH_EXAMPLE_SHORT = 'real_l_chassis001_.chassis001.Box.Face3'

#: Deeply nested example: an imported assembly keeps every level of its tree.
_PLACEMENT_PATH_EXAMPLE_DEEP = (
    'real_l_servo001_.servo002.servo_asm.mount_asm.part001.Part__Feature001.Face138'
)

#: The reference-path rule of the Set Placement tools, in one paragraph.
#:
#: ``set_placement_fast`` / ``set_placement_sensor`` read a FreeCAD SELECTION and
#: return a bare ``False`` when the selection cannot be used — the result carries
#: no geometry, so a path that resolved to the WRONG element produces exactly the
#: same failure as a wrong selection order. The error therefore states the format
#: rule and a working example instead of implying that only the order was wrong.
_PLACEMENT_PATH_RULE = (
    'A reference must be an LCS or a face/edge/vertex of the Real element of a '
    'robot link, written "<real_link>.<inner_link_name>.<feature>.<subelement>" '
    'with EVERY level of the tree spelled out - e.g. "{short}" '
    '(a deeply nested imported assembly keeps all of its levels, e.g. "{deep}"). '
    'Three path variants can never work: a shortened path (a link renumbers the '
    'subelements of the shape it links, so the shortened path names a DIFFERENT '
    'face), a path that stops on a container (App::Part, App::Link, '
    'PartDesign::Body own no faces - the path must reach the shape object), and '
    'a path that hops into the source object the link points to (its '
    'LinkedObject, the original part shared by every link filled from it). '
    'Copy the paths from Reference{{real_link, inner_link, feature, prefix, '
    'example}} of get_objects_info instead of writing them by hand.'
)


def _placement_path_rule() -> str:
    """Return the reference-path rule with its two concrete examples filled in."""
    return _PLACEMENT_PATH_RULE.format(
        short=_PLACEMENT_PATH_EXAMPLE_SHORT,
        deep=_PLACEMENT_PATH_EXAMPLE_DEEP,
    )


def set_placement_between(
    target: str,
    ref1: str,
    ref2: str,
    move: str = 'leaf',
) -> dict[str, Any]:
    """Join ref2 (child) onto ref1 (parent) by centers; default positioning method."""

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
            raise RuntimeError(
                'set_placement_fast failed. Check the selection order and link '
                'chain: ref1 must be on the PARENT link (or its Real '
                'element), ref2 on the CHILD link, and the two links must be '
                'connected by a joint. The reference PATH FORMAT may also be '
                'unsuitable - this failure is returned whenever a reference '
                'does not resolve to the intended face, edge, vertex or LCS, '
                'so a path of the wrong shape fails exactly like a wrong '
                'selection order. ' + _placement_path_rule(),
            )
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
    """Create an LCS on a face/edge/vertex of a link Real element."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        link_obj = _resolve_link(link)
        real_link = _find_link_real_element(link_obj)
        # Select the subelement on the Real element. The path must be COMPLETE:
        # every object between the Real element link and the shape is written
        # out, because a link renumbers the sub-elements of the shape it links,
        # so a shortened path addresses another element (see
        # _subelement_path_candidates). Only Name/Label mixups are tolerated.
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
    """Show only Real elements, hide Visual and Collision; call before positioning."""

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


#: The level-of-detail links a ``Cross::Link`` keeps in its ``Group``, each with
#: the view flag that switches it on. ``link_proxy._add_fc_links_lod()`` names
#: them ``real_<link label>_``, ``visual_...`` and ``collision_...``, so the
#: prefix IS the level of detail (the URDF "visual" element is called Visual
#: here, not Vision).
_LOD_FLAGS: dict[str, str] = {
    'real': 'ShowReal',
    'visual': 'ShowVisual',
    'collision': 'ShowCollision',
}


def _link_lod_links(
    link_obj: fc.DocumentObject,
    lod: str,
) -> list[fc.DocumentObject]:
    """Return the ``App::Link`` objects a link holds for one level of detail.

    A ``Cross::Link`` draws its Real, Visual and Collision elements through ONE
    ``App::Link`` per element (see ``link_proxy._add_fc_links_lod``), and those
    links - not the source objects - carry the link's own placement. They are
    found by their name prefix and by having a ``LinkedObject``.
    """
    prefix = f'{lod}_'
    found: list[fc.DocumentObject] = []
    for child in list(getattr(link_obj, 'Group', []) or []):
        if not _obj_name(child).startswith(prefix):
            continue
        if 'LinkedObject' not in list(getattr(child, 'PropertiesList', []) or []):
            continue
        found.append(child)
    return found


def _lod_display_objects(
    lod_link: fc.DocumentObject,
) -> list[fc.DocumentObject]:
    """Return the objects that DRAW one Real/Visual/Collision element chain.

    The walk STAYS ON THE LINK: the ``real_...``/``visual_...``/``collision_...``
    link itself is always part of the chain, and so is the ``Tip`` of every body
    it resolves - with the tip hidden a link falls back to the FIRST feature of
    the chain and draws a half-built part (see ``_linked_tips``). The
    ``LinkedObject`` SOURCE is never returned: a link already draws the shape it
    points at, so showing the source would draw a second copy at the source's
    own placement, which is exactly what ``robot_parts_origins`` exists to
    prevent.

    A link that resolves a body's tip draws through that tip alone, so its
    expanded ``Group`` is not walked (it would draw a SECOND copy of the same
    body, see ``_capture_display_chain``). A link to an imported ``App::Part``
    has no tip at all: there its element children under ``Group`` ARE the
    drawing and are followed, nested links included.
    """
    found: list[fc.DocumentObject] = []
    seen: set[int] = set()

    def _add(item: Optional[fc.DocumentObject]) -> None:
        if item is None or id(item) in seen:
            return
        if _is_origin_object(item) or getattr(item, 'ViewObject', None) is None:
            return
        seen.add(id(item))
        found.append(item)

    stack: list[Optional[fc.DocumentObject]] = [lod_link]
    while stack:
        obj = stack.pop()
        if obj is None or id(obj) in seen:
            continue
        if _is_origin_object(obj) or getattr(obj, 'ViewObject', None) is None:
            continue
        seen.add(id(obj))
        found.append(obj)
        tips = _linked_tips(obj) if _is_freecad_link(obj) else []
        if tips:
            # A tip-resolving link draws through its tips; walking its expanded
            # ``Group`` as well would draw a second copy of the same body.
            for tip in tips:
                _add(tip)
            continue
        stack.extend(list(getattr(obj, 'Group', []) or []))
        stack.append(getattr(obj, 'Tip', None))
    return found


#: Folders whose content is part of what a user wants to SEE with the robot even
#: though it is not a robot link: the wire harnesses and the cables between the
#: electronics, and the fasteners that bolt the assembly together. None of them
#: is a link of the kinematic tree (a wire must never become one, and a screw is
#: a separate purchased object, never a body of the robot), so
#: ``set_robot_visible`` treats these folders as an EXCEPTION and keeps them
#: visible even with ``hide_other_objects=True``.
_WIRING_HARNESS_GROUPS = ('WiringHarnesses', 'WiringHarness')
_FASTENER_GROUPS = ('fasteners', 'Fasteners', 'Fastener')


def _find_named_groups(
    doc: fc.Document,
    names: tuple[str, ...],
) -> list[fc.DocumentObject]:
    """Return the top-level containers of ``doc`` whose Name or Label is wanted."""
    wanted = {str(item) for item in names}
    found: list[fc.DocumentObject] = []
    for obj in list(doc.Objects):
        obj_names = {_obj_name(obj), str(getattr(obj, 'Label', '') or '')}
        if obj_names & wanted:
            found.append(obj)
    return found


def _find_wiring_harness_groups(
    doc: fc.Document,
) -> list[fc.DocumentObject]:
    """Return the top-level wire-harness containers of ``doc`` by Name or Label."""
    return _find_named_groups(doc, _WIRING_HARNESS_GROUPS)


def _find_fastener_groups(
    doc: fc.Document,
) -> list[fc.DocumentObject]:
    """Return the top-level fastener containers of ``doc`` by Name or Label."""
    return _find_named_groups(doc, _FASTENER_GROUPS)


def _group_display_objects(
    root: fc.DocumentObject,
) -> list[fc.DocumentObject]:
    """Return ``root`` and every object that really DRAWS its content.

    A group draws none of its children by itself, so the whole subtree is walked
    down to the objects with geometry (and the ``Tip`` of every body, without
    which a body is drawn half built). The ``LinkedObject`` SOURCE of a link is
    never returned, so an element of the folder does not draw a second copy of a
    part; a link's own ``Tip`` chain is returned instead, exactly as
    ``_lod_display_objects`` does for a robot link.
    """
    found: list[fc.DocumentObject] = []
    seen: set[int] = set()
    stack: list[Optional[fc.DocumentObject]] = [root]
    while stack:
        obj = stack.pop()
        if obj is None or id(obj) in seen:
            continue
        if _is_origin_object(obj) or getattr(obj, 'ViewObject', None) is None:
            continue
        seen.add(id(obj))
        found.append(obj)
        tips = _linked_tips(obj) if _is_freecad_link(obj) else []
        if tips:
            stack.extend(tips)
            continue
        stack.extend(list(getattr(obj, 'Group', []) or []))
        stack.append(getattr(obj, 'Tip', None))
    return found


def set_robot_visible(
    robot: str = '',
    hide_other_objects: bool = True,
) -> dict[str, Any]:
    """Show the robot, the wire harnesses and the fasteners; hide everything else."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        if robot:
            robots = [_resolve_robot(robot)]
        else:
            robots = [obj for obj in doc.Objects if is_robot(obj)]
        if not robots:
            raise RuntimeError('No robot found in the active document.')

        #: Everything that has to stay visible: the robot, its links and the
        #: element chains the links are currently set to display.
        keep: list[fc.DocumentObject] = []
        keep_ids: set[int] = set()

        def _keep(obj: Optional[fc.DocumentObject]) -> None:
            if obj is None or id(obj) in keep_ids:
                return
            if getattr(obj, 'ViewObject', None) is None:
                return
            keep_ids.add(id(obj))
            keep.append(obj)

        links_report: dict[str, Any] = {}
        closed: list[fc.DocumentObject] = []
        for robot_obj in robots:
            _keep(robot_obj)
            # The request is "the whole robot": a joint carries the axis marker
            # of the joint it drives, so it is part of what is shown.
            for joint in robot_obj.Proxy.get_joints():
                _keep(joint)
            for link in robot_obj.Proxy.get_links():
                _keep(link)
                vobj = getattr(link, 'ViewObject', None)
                entry: dict[str, Any] = {}
                for lod, flag in _LOD_FLAGS.items():
                    enabled = True
                    if vobj is not None:
                        try:
                            enabled = bool(getattr(vobj, flag, True))
                        except Exception:  # noqa: BLE001 - a flag without value.
                            enabled = True
                    lod_links = _link_lod_links(link, lod)
                    entry[lod] = {
                        'enabled': enabled,
                        'links': [_obj_name(item) for item in lod_links],
                    }
                    for lod_link in lod_links:
                        if enabled:
                            for obj in _lod_display_objects(lod_link):
                                _keep(obj)
                        else:
                            closed.append(lod_link)
                links_report[_obj_name(link)] = entry

        # The wire harnesses and the fasteners are NOT robot links and never may
        # be, but they are part of the picture: both folders are kept visible
        # together with the robot even when ``hide_other_objects`` closes
        # everything else. Each container and every object that draws inside it
        # are shown, so the folder is really on screen and not merely un-hidden
        # at the top level.
        harnesses = _find_wiring_harness_groups(doc)
        harness_objects: list[str] = []
        for harness in harnesses:
            for obj in _group_display_objects(harness):
                harness_objects.append(_obj_name(obj))
                _keep(obj)

        fastener_folders = _find_fastener_groups(doc)
        fastener_objects: list[str] = []
        for folder in fastener_folders:
            for obj in _group_display_objects(folder):
                fastener_objects.append(_obj_name(obj))
                _keep(obj)

        # Show first: a ``Cross::Link`` GATES its children and FreeCAD passes its
        # own visibility down to them, so the level of detail switched OFF has to
        # be closed AFTERWARDS, otherwise that propagation re-opens it.
        shown: list[str] = []
        for obj in keep:
            previous = _write_visibility(obj, True)
            if previous is not None and not previous:
                shown.append(_obj_name(obj))

        # Close the levels of detail that are switched off, together with the
        # tree each of them draws. Any object a shown chain needs is skipped.
        hidden: list[str] = []
        for lod_link in closed:
            for obj in _lod_display_objects(lod_link):
                if id(obj) in keep_ids:
                    continue
                previous = _read_visibility(obj)
                if not previous:
                    continue
                if _write_visibility(obj, False) is not None:
                    hidden.append(_obj_name(obj))

        # Everything else in the document - the originals parked in
        # ``robot_parts_origins``, the not-yet-used objects in ``tmp``, the
        # helpers - is hidden, so the assembly on screen is exactly the robot
        # with its harnesses and fasteners.
        #
        # ONLY the top-level objects of the document are touched: hiding a whole
        # tree down to its ``Tip`` would also close the bodies of a part whose
        # container is already hidden, and a later "show" of that container
        # would not bring them back. A hidden top-level container draws nothing,
        # which is exactly what is wanted.
        hidden_others: list[str] = []
        if hide_other_objects:
            for obj in list(doc.Objects):
                if id(obj) in keep_ids or _is_origin_object(obj):
                    continue
                if getattr(obj, 'ViewObject', None) is None:
                    continue
                if not _read_visibility(obj):
                    continue
                if _write_visibility(obj, False) is not None:
                    hidden_others.append(_obj_name(obj))

        if shown or hidden or hidden_others:
            try:
                doc.recompute()
            except Exception:  # noqa: BLE001 - a redraw failure is not fatal.
                pass
            try:
                fcgui.update()
            except Exception:  # noqa: BLE001 - headless FreeCAD has no GUI.
                pass

        return {
            'status': 'ok',
            'document': doc.Name,
            'robots': [r.Name for r in robots],
            'links': links_report,
            'shown': shown,
            'hidden': hidden,
            'hidden_others': hidden_others,
            'hide_other_objects': bool(hide_other_objects),
            'wiring_harnesses': [_obj_name(item) for item in harnesses],
            'harness_objects': harness_objects,
            'fasteners': [_obj_name(item) for item in fastener_folders],
            'fastener_objects': fastener_objects,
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
    object_names: list[str],
    material_card_path: Optional[str] = None,
    density: Optional[float] = None,
    card_name: Optional[str] = None,
) -> dict[str, Any]:
    """Set the material or only the density of robots/links; links inherit the robot material."""

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        wanted = [str(item).strip() for item in (object_names or []) if str(item).strip()]
        if not wanted:
            raise RuntimeError(
                'The "object_names" argument must contain at least one link or robot.',
            )
        if density is not None and density <= 0.0:
            raise RuntimeError('Density must be strictly positive.')
        if density is None and not material_card_path:
            raise RuntimeError('Provide either material_card_path or density.')

        # A material card is only resolved when no explicit density is given:
        # an explicit density is used directly for the mass and the inertia,
        # without reading a card.
        wanted_card_name = card_name or ''
        resolved_path: Optional[str] = None
        card_density = ''
        if density is None and material_card_path:
            resolved_path = material_card_path
            if not os.path.isfile(resolved_path):
                # Treat the value as a material name and try to locate the card.
                resolved_path = _find_material_card(resolved_path)
                if resolved_path is None:
                    raise RuntimeError(
                        f'Material card not found: "{material_card_path}". '
                        'Provide a valid .FCMat path or a known material name.',
                    )
            # Read the density from the card once; it applies to every object.
            try:
                from importFCMat import read as read_fcmat
                card_density = read_fcmat(resolved_path).get('Density', '')
            except Exception:  # noqa: BLE001 - a card without density is fine.
                card_density = ''
            wanted_card_name = wanted_card_name or Path(resolved_path).stem
        elif density is not None and material_card_path:
            # An explicit density wins: the card is not stored (it would shadow
            # the density). Only its name is kept for the report.
            wanted_card_name = wanted_card_name or Path(material_card_path).stem

        objects: dict[str, Any] = {}
        errors: dict[str, str] = {}
        with _transaction(doc, 'MCP: set material'):
            for name in wanted:
                try:
                    obj = _resolve_object_in(doc, name)
                except RuntimeError as exc:
                    errors[name] = str(exc)
                    continue
                if not (is_link(obj) or is_robot(obj)):
                    errors[name] = (
                        f'Object "{name}" is not a Cross::Link or Cross::Robot.'
                    )
                    continue
                if resolved_path:
                    obj.MaterialCardPath = resolved_path
                    obj.MaterialCardName = wanted_card_name
                    # Keep a previously set density if the card has none.
                    obj.MaterialDensity = card_density or str(
                        getattr(obj, 'MaterialDensity', '') or '',
                    )
                else:
                    # Density only: drop any card so the density is authoritative
                    # and used directly for the mass and the inertia.
                    obj.MaterialCardPath = ''
                    obj.MaterialCardName = wanted_card_name or 'Density'
                    obj.MaterialDensity = f'{density} kg/m^3'
                objects[obj.Name] = {
                    'label': getattr(obj, 'Label', ''),
                    'MaterialCardPath': str(getattr(obj, 'MaterialCardPath', '') or ''),
                    'MaterialCardName': str(getattr(obj, 'MaterialCardName', '') or ''),
                    'MaterialDensity': str(getattr(obj, 'MaterialDensity', '') or ''),
                }
        if not objects:
            details = '; '.join(f'{name}: {err}' for name, err in errors.items())
            raise RuntimeError(f'No material was set. {details}')
        result: dict[str, Any] = {
            'status': 'ok' if not errors else 'partial',
            'objects': objects,
            'count': len(objects),
        }
        if errors:
            result['errors'] = errors
        return result

    return run_on_main_thread(_impl)


def calculate_mass_and_inertia(robot_or_link_labels: list[str]) -> dict[str, Any]:
    """Calculate mass, inertia and center of mass; links need material and shape."""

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
    """Set joint values of a robot; degrees for revolute, millimetres for prismatic."""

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
    """List available ros2_control controllers and broadcasters to add."""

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
    """Add a ros2_control controller or broadcaster to a robot."""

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
    """List the configurable parameters of a controller."""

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
    """Set one controller parameter; distances are in metres."""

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
    """Set several controller parameters at once."""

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
    ``'link'`` or ``'joint'``.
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
    for suffix in (' (link)', ' (joint)'):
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
        # A sensor is hosted by a link or by a joint only — never by a robot.
        if is_link(parent) or is_joint(parent):
            parts.append({'name': parent.Name, 'type': getattr(parent, '_Type', '')})
    info['AttachedTo'] = parts
    return info


def list_sensor_types() -> dict[str, Any]:
    """List available sensors, grouped by the element they attach to."""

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
    """Add a sensor to a link or a joint; a link sensor needs its own dedicated link."""
    doc = _active_doc()

    def _impl() -> dict[str, Any]:
        parent = _resolve_object(element)
        if not (is_link(parent) or is_joint(parent)):
            raise RuntimeError(
                f'Object "{element}" is not a Cross::Link or Cross::Joint. A '
                'sensor cannot be attached to a robot: attach it to a link or '
                'a joint instead.',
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
    """Connect a forward-looking sensor link to its parent and aim it along local X."""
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
                    'by a joint. The reference PATH FORMAT may also be '
                    'unsuitable - this failure is returned whenever a '
                    'reference does not resolve to the intended face, edge, '
                    'vertex or LCS, so a path of the wrong shape fails exactly '
                    'like a wrong selection order. ' + _placement_path_rule(),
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
    """Return a JSON description of the scene."""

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

#: Face-count budget (child + parent) up to which the exact minimum distance
#: (``distToShape``) is cheap enough to always be computed. ``distToShape``
#: cost grows with the PRODUCT of the face counts: a 2847-face bracket against
#: a 262-face chassis took **729 s** for one call, so above the budget the
#: shapes are first clipped to the other's padded bounding box and the value is
#: flagged as not exact when even that cannot be finished. A typical designed
#: pair (a 80-face bracket against a 60-face plate) stays below the budget and
#: keeps the plain, unconditionally exact calculation.
_OVERLAP_DISTANCE_FACE_BUDGET = 1000

#: Face-count budget for the boolean intersection, counted on the trimmed
#: shapes (the fewer-faced one clipped, the other's stray solids dropped). A
#: detailed but sane link stays far below it (2671 faces -> 10 s), a
#: pathological model is refused instead of hanging the main thread for hours.
_OVERLAP_BOOLEAN_FACE_BUDGET = 20000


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


def _aabb_gap(
    child_ranges: dict[str, list[float]],
    parent_ranges: dict[str, list[float]],
) -> float:
    """Return the distance between the two AABBs (0 when they touch/overlap).

    This is a cheap, always-available **lower bound** of the real minimum
    distance and the first test of the overlap check: when the boxes are apart
    the solids cannot intersect, so no boolean has to be computed at all.
    """
    squared = 0.0
    for axis in ('x', 'y', 'z'):
        lo = max(child_ranges[axis][0], parent_ranges[axis][0])
        hi = min(child_ranges[axis][1], parent_ranges[axis][1])
        if lo > hi:
            squared += (lo - hi) ** 2
    return math.sqrt(squared)


def _prune_solids(
    shape: Any,
    ranges: dict[str, list[float]],
    pad: float = 0.0,
) -> Any:
    """Drop the solids of ``shape`` whose bounding box is outside ``ranges``.

    A solid whose bounding box misses the other shape's box cannot belong to
    the intersection and cannot hold the closest point, so keeping it only
    slows the boolean and the distance down. The solids that survive are
    returned as a compound; a shape without solids (or when nothing can be
    dropped) is returned untouched, so the result is always usable geometry.
    """
    import Part

    try:
        solids = shape.Solids
    except Exception:  # noqa: BLE001 - shape without a solid inventory.
        return shape
    if not solids:
        return shape
    kept = []
    for solid in solids:
        try:
            box = solid.BoundBox
        except Exception:  # noqa: BLE001
            return shape
        apart = (
            box.XMax < ranges['x'][0] - pad or box.XMin > ranges['x'][1] + pad
            or box.YMax < ranges['y'][0] - pad or box.YMin > ranges['y'][1] + pad
            or box.ZMax < ranges['z'][0] - pad or box.ZMin > ranges['z'][1] + pad
        )
        if not apart:
            kept.append(solid)
    if len(kept) == len(solids) or not kept:
        return shape
    if len(kept) == 1:
        return kept[0]
    return Part.makeCompound(kept)


def _clip_to_ranges(
    shape: Any,
    ranges: dict[str, list[float]],
    pad: float,
) -> Any:
    """Return ``shape`` clipped to the ``ranges`` box grown by ``pad``.

    Clipping removes the geometry lying outside the other shape's bounding box
    (grown by ``pad``). Such geometry cannot belong to the intersection, and
    when ``pad`` bounds the minimum distance it cannot carry the closest
    point either, so neither the overlap volume nor the distance changes while
    the boolean/distance work shrinks by orders of magnitude.

    The untouched shape is returned when the clip fails or removes everything,
    so a caller never receives an empty shape where geometry existed.
    """
    import Part

    x_min, x_max = ranges['x']
    y_min, y_max = ranges['y']
    z_min, z_max = ranges['z']
    try:
        box = Part.makeBox(
            (x_max - x_min) + 2.0 * pad,
            (y_max - y_min) + 2.0 * pad,
            (z_max - z_min) + 2.0 * pad,
            fc.Vector(x_min - pad, y_min - pad, z_min - pad),
        )
        clipped = shape.common(box)
    except Exception:  # noqa: BLE001 - a failed clip must not break the test.
        return shape
    if clipped.isNull() or not clipped.Faces:
        return shape
    return clipped


def _shape_sample_point(shape: Any) -> Optional[fc.Vector]:
    """Return a point that lies ON ``shape`` (a valid distance probe).

    The bounding-box centre is not used: on a hollow part it may sit in empty
    space, which would break the bound derived from it.
    """
    try:
        vertexes = shape.Vertexes
        if vertexes:
            return vertexes[0].Point
    except Exception:  # noqa: BLE001 - shape without a vertex inventory.
        pass
    try:
        return shape.CenterOfMass
    except Exception:  # noqa: BLE001
        return None


def _min_distance_bounded(
    child_shape: Any,
    parent_shape: Any,
    child_ranges: dict[str, list[float]],
    parent_ranges: dict[str, list[float]],
    tol: float,
) -> tuple[Optional[float], bool]:
    """Return ``(min_distance, exact)`` between the two shapes.

    ``distToShape`` compares every face pair, so on detailed parts it takes
    minutes (measured: 729 s for 2847 x 262 faces). The call is therefore
    bounded:

    1. Within ``_OVERLAP_DISTANCE_FACE_BUDGET`` faces it runs on the whole
       shapes and the value is exact.
    2. Above the budget, both shapes are first clipped to the other's bounding
       box grown by a proven upper bound ``U`` of the distance (the distance
       between two points that lie ON the shapes). Any point farther than ``U``
       from the other box cannot be the closest one, so the clipped pair has
       the same minimum distance — still exact, but on a fraction of the faces.
    3. When even that fails, ``(None, False)`` is returned and the caller
       reports ``aabb_gap`` (a lower bound) instead of a wrong number.
    """
    try:
        if (
            len(child_shape.Faces) + len(parent_shape.Faces)
            <= _OVERLAP_DISTANCE_FACE_BUDGET
        ):
            return child_shape.distToShape(parent_shape)[0], True
    except Exception:  # noqa: BLE001
        return None, False
    child_point = _shape_sample_point(child_shape)
    parent_point = _shape_sample_point(parent_shape)
    if child_point is None or parent_point is None:
        return None, False
    pad = (child_point - parent_point).Length + tol
    child_arg = _clip_to_ranges(
        _prune_solids(child_shape, parent_ranges, pad), parent_ranges, pad,
    )
    parent_arg = _clip_to_ranges(
        _prune_solids(parent_shape, child_ranges, pad), child_ranges, pad,
    )
    try:
        return child_arg.distToShape(parent_arg)[0], True
    except Exception:  # noqa: BLE001
        return None, False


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

    The work is bounded so a detailed part can never hang the tool:

    - separate bounding boxes → **no boolean at all** (the solids are provably
      apart);
    - overlapping boxes → the solids lying outside the other's bounding box are
      dropped and only the FEWER-faced shape is clipped to that box before the
      boolean, which keeps the intersection small;
    - the minimum distance is read as ``0`` when the solids intersect (a fact,
      no computation) and is otherwise budgeted by
      ``_min_distance_bounded``.
    """
    started = time.monotonic()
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
    aabb_gap = _aabb_gap(child_ranges, parent_ranges)
    common_volume = 0.0
    solid_test_ok = True
    skipped = ''
    if not aabb_overlap:
        # No common extent on at least one axis (the boxes are apart or merely
        # touching), so the solids cannot intersect: the expensive boolean is
        # skipped entirely.
        skipped = 'no common extent on at least one axis (apart or only touching)'
    else:
        # Keep only the solids whose box reaches the other shape and clip the
        # shape with fewer faces: the intersection is then computed against
        # small geometry (24 s -> 10 s on the 2847/262-face pair, where the
        # 2671 pruned child faces are the remaining cost).
        if len(parent_shape.Faces) <= len(child_shape.Faces):
            parent_arg = _clip_to_ranges(parent_shape, child_ranges, tol)
            child_arg = _prune_solids(child_shape, parent_ranges)
        else:
            parent_arg = _prune_solids(parent_shape, child_ranges)
            child_arg = _clip_to_ranges(child_shape, parent_ranges, tol)
        face_count = len(parent_arg.Faces) + len(child_arg.Faces)
        if face_count > _OVERLAP_BOOLEAN_FACE_BUDGET:
            solid_test_ok = False
            skipped = (
                f'{face_count} faces after trimming exceed the boolean budget '
                f'({_OVERLAP_BOOLEAN_FACE_BUDGET}); the verdict comes from the '
                'bounding boxes and the minimum distance'
            )
        else:
            try:
                common_volume = child_arg.common(parent_arg).Volume
            except Exception:  # noqa: BLE001
                solid_test_ok = False
    if solid_test_ok:
        overlap = common_volume > _OVERLAP_VOLUME_TOL
    else:
        # Fall back to the AABB test only if the solid test failed.
        overlap = aabb_overlap and aabb_gap <= tol
    if overlap:
        # Intersecting solids touch by definition: the minimum distance is 0
        # and «distToShape» never has to run.
        min_distance, min_distance_exact = 0.0, True
    else:
        min_distance, min_distance_exact = _min_distance_bounded(
            child_shape, parent_shape, child_ranges, parent_ranges, tol,
        )
    result: dict[str, Any] = {
        'parent': parent_obj.Name,
        'child': child_obj.Name,
        'overlap': bool(overlap),
        'common_volume': common_volume,
        'solid_test_ok': solid_test_ok,
        'aabb_overlap': aabb_overlap,
        'overlap_axes': overlap_axes,
        'min_distance': min_distance,
        'min_distance_exact': min_distance_exact,
        'aabb_gap': aabb_gap,
        'tolerance': tol,
        'axes': axes,
        'faces': {
            'parent': len(parent_shape.Faces),
            'child': len(child_shape.Faces),
        },
        'duration_s': round(time.monotonic() - started, 3),
    }
    if skipped:
        result['boolean_skipped'] = skipped
    return result


def _face_info(
    face: Any,
    index: int,
    ancestor_placement: fc.Placement,
    shape: Any = None,
    name_index: Optional[dict[int, str]] = None,
) -> dict[str, Any]:
    """Return the spatial description of a single face (global coordinates).

    ``index`` is the 1-based number that makes ``Face<index>`` address this
    face in the object (the caller resolves it with ``_face_name``, so a face
    list that FreeCAD numbers differently is reported correctly). The
    description contains the centre of mass, the surface type, the area and the
    face's vertices, so the agent can understand where the face lies.
    ``ancestor_placement`` is applied to the shape's points (which are already
    placed by the object's own placement) to reach global coordinates.

    The ``vertices`` of a face are named as they are named INSIDE the object
    (``Vertex60``), not by their position in the face's own ``Vertexes`` list,
    because only the object-level name can be used in a subelement reference.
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
            _vertex_info(
                vertex,
                i + 1,
                ancestor_placement,
                _object_vertex_name(vertex, shape, name_index),
            )
            for i, vertex in enumerate(face.Vertexes)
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
    vertex: Any,
    index: int,
    ancestor_placement: fc.Placement,
    name: Optional[str] = None,
) -> dict[str, Any]:
    """Return the spatial description of a single vertex (global coordinates).

    Called for the vertices of a face only: ``index`` is the 1-based position in
    that face's own ``Vertexes`` list. ``name`` is the name the vertex carries
    INSIDE the object (``Vertex60``), i.e. the name a subelement reference
    resolves; it falls back to ``Vertex<index>`` when it cannot be determined.
    ``ancestor_placement`` is applied to the shape's point (already placed by the
    object's own placement) to reach global coordinates.
    """
    resolved_name = name or f'Vertex{index}'
    return {
        'index': index,
        'name': resolved_name,
        'point': _vector_to_list(ancestor_placement.multVec(vertex.Point)),
    }


def _object_geometry_info(
    obj: fc.DocumentObject,
    max_internal_geometry_items: int,
) -> dict[str, Any]:
    """Return the faces of an object in global coordinates.

    Every face carries its own ``vertices``, so there is no separate top-level
    vertex list: a vertex is always reported by the face that uses it, under the
    name the object gives it. ``vertex_count`` still reports the total.
    """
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
    # The object-level vertex names, so a face vertex is reported under the name
    # a subelement reference resolves (``Vertex60``), not under its position in
    # the face's own vertex list.
    name_index = _vertex_name_index(shape)
    faces = list(shape.Faces)
    truncated = len(faces) > max_internal_geometry_items
    if truncated:
        faces = faces[:max_internal_geometry_items]
    result['faces'] = []
    for face in faces:
        index, verified = _face_name(shape, face)
        info = _face_info(face, index, ancestor_placement, shape, name_index)
        if not verified:
            info['name_unverified'] = True
        result['faces'].append(info)
    if truncated:
        result['faces_truncated'] = True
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


def _link_display_info(obj: fc.DocumentObject) -> dict[str, Any]:
    """Report HOW an ``App::Link`` decides what to draw.

    A link to a ``PartDesign::Body`` can be told to show only ONE element of
    the source's build chain through ``ShowElement`` (``LinkMode`` /
    ``ElementCount`` control the same machinery). Such a link reports its full
    ``Shape`` - every measurement tool sees the complete part - while the 3D
    view draws only the named feature, so a snapshot of the link looks like a
    half-built part. The setting is therefore reported next to the visibility:
    it is the second reason (besides a hidden ``Tip``) why a visible object can
    draw less than its own shape.
    """
    info: dict[str, Any] = {}
    for prop in ('ShowElement', 'LinkMode', 'ElementCount', 'VisibilityList'):
        if prop not in list(getattr(obj, 'PropertiesList', []) or []):
            continue
        try:
            value = getattr(obj, prop)
        except Exception:  # noqa: BLE001 - a property that cannot be read.
            continue
        if isinstance(value, (list, tuple)):
            info[prop] = [_obj_name(item) for item in value]
        else:
            info[prop] = str(value) if value is not None else None
    linked = getattr(obj, 'LinkedObject', None)
    if isinstance(linked, (list, tuple)):
        linked = linked[0] if linked else None
    if linked is not None and hasattr(linked, 'Name'):
        info['LinkedObject'] = _obj_name(linked)
    return info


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
    used by ``move_objects_to_document`` and a STEP import of a catalog part —
    build the view providers from scratch, so a body can arrive with a HIDDEN
    tip: every data-level tool then reports the object as present while the 3D
    view and every snapshot show it EMPTY. That is the reason a freshly
    transferred part "is not visible in the document".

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
    info.update(_link_display_info(obj))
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
        info['MaterialDensity'] = str(getattr(obj, 'MaterialDensity', '') or '')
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
    max_internal_geometry_items: int = 100,
) -> dict[str, Any]:
    """Return details of several objects in one call: groups, references, face geometry."""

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
    """Show or hide objects and their build-chain Tip; a hidden Tip draws nothing."""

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
    """Recompute the document; return console errors and invalid objects to repair."""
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
    """Test whether two objects overlap; read the ``overlap`` boolean, touching is not."""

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


def _robot_link_subelement_shape(
    doc: fc.Document,
    info: dict[str, str],
) -> tuple[Optional[Any], Optional[fc.DocumentObject], bool]:
    """Return ``(shape, shape_obj, is_global)`` of a VERIFIED Real-element path.

    ``info`` comes from ``_select_link_subelement``: ``object`` is the Real
    element link and ``subelement`` a path inside its tree that was already
    checked to resolve to a real face, edge or vertex. ``support`` names the
    leaf object that actually owns that face/edge/vertex.

    Three readers are tried, in this order:

    1. ``real_link.getSubObject(sub)`` — walks the ``App::Link`` chain from the
       top, so it also applies every placement on the way down and the shape is
       already GLOBAL (``is_global`` True).
    2. The VERIFIED support object — ``getSubObject`` refuses a path that goes
       through a nested container (``real_l_..._/RS002/RS02/<feature>`` is a
       legal reference but not a legal ``getSubObject`` chain), while reading
       the same sub-element straight from the leaf object always works. What
       comes back is in the leaf's own coordinate system (``is_global``
       False), so the caller places it with ``_placed_subelement_shape``.
    3. The FreeCAD selection — the fallback of last resort; it can resolve
       through links differently from ``getSubObject``.
    """
    real_link = doc.getObject(info.get('object', ''))
    sub = info.get('subelement', '')
    if real_link is None or not sub:
        return None, None, False
    try:
        shape = real_link.getSubObject(sub)
    except Exception:  # noqa: BLE001
        shape = None
    if shape is not None and not _is_null_shape(shape):
        return shape, real_link, True
    # The verified leaf owner (``_select_link_subelement`` recorded it): the
    # path was checked against THAT object, so its sub-element is the geometry
    # the reference names - no guessing between candidates.
    support = info.get('support', '')
    owner_name = support.rsplit('.', 1)[0] if '.' in support else ''
    token = support.rsplit('.', 1)[-1] if support else ''
    owner = doc.getObject(owner_name) if owner_name else None
    if owner is not None and token and owner is not real_link:
        try:
            shape = owner.getSubObject(token)
        except Exception:  # noqa: BLE001
            shape = None
        if shape is not None and not _is_null_shape(shape):
            return shape, owner, False
    shape = None
    shape_obj = None
    try:
        fcgui.Selection.clearSelection()
        fcgui.Selection.addSelection(doc.Name, real_link.Name, sub)
        for entry in fcgui.Selection.getSelectionEx(doc.Name, 0):
            subs = list(getattr(entry, 'SubObjects', []) or [])
            if not subs:
                continue
            # The entry may report the RESOLVED object and a subelement name
            # with a different prefix (FreeCAD resolves the path through the
            # link chain), so the sub-shape it hands back is taken as the
            # element that was asked for. The path was verified beforehand, so
            # this is not a guess between several elements.
            shape, shape_obj = subs[0], entry.Object
            break
    except Exception:  # noqa: BLE001
        shape = None
    finally:
        try:
            fcgui.Selection.clearSelection()
        except Exception:  # noqa: BLE001
            pass
    return shape, shape_obj, False


def _measure_reference(
    doc: fc.Document,
    ref: str,
    only_robot_link: Optional[bool] = None,
) -> dict[str, Any]:
    """Resolve a measurement reference to geometry in GLOBAL coordinates.

    A reference MUST be a full subelement path
    ``<real_link>.<inner_link_name>.<feature>.<subelement>`` — the same format
    as ``set_placement_between``: EVERY level is named (a link renumbers the
    sub-elements of the shape it links, so a shortened path resolves to another
    element; only Name/Label mixups are tolerated) — or an LCS (its origin is
    the measured point).

    A bare object name (a robot link ``l_...``, its Real element
    ``real_l_...`` or any other whole object) is REJECTED: such an object has
    no geometry of its own (an ``App::Link`` has an empty ``Shape``), so a
    measurement on it would be meaningless. The error names the exact
    subelement prefix to use instead.

    ``only_robot_link`` decides WHICH geometry a subelement path may name — it
    is an ADDRESSING switch, not a framing one:

    - ``True`` (STRICT) — the path must belong to the DYNAMIC Real element of a
      robot link, i.e. the place the link actually sits. A prefix of the robot
      link (``l_...``) or of its Real element (``real_l_...``) is accepted (the
      first is rewritten to the second) and every other object is REFUSED with
      the reason: a source body shared by several links must not be photographed
      through one of them.
    - ``False`` (LENIENT) — the path is read on the object the caller named, so a
      face of a plain ``Part::Feature``, a body tip or an ``App::Part`` (its
      aggregated shape) can be measured in its own right.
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
    # A subelement path. ``only_robot_link=True`` resolves it on the Real
    # element of a robot link (the link's dynamic geometry); ``False`` resolves
    # it on the objects the caller named, so a face of a plain part, body or
    # App::Part can be measured and photographed in its own right.
    if only_robot_link is True:
        # STRICT addressing. ``_select_link_subelement`` accepts a "real_l_..."
        # or an "l_..." prefix (the second is rewritten to the first) and a leaf
        # inside the Real tree, verifies that the path really resolves to a
        # face/edge/vertex of THAT tree, and refuses everything else with the
        # reason — the source body a link was filled from is exactly what must
        # not be photographed through the link.
        try:
            info = _select_link_subelement(doc, ref, strict=True)
        except RuntimeError as error:
            raise RuntimeError(
                f'{error} only_robot_link=true accepts ONLY a path that starts '
                'at a robot link ("l_...") or at its Real element '
                '("real_l_..."): that is where the link actually sits. Pass '
                'only_robot_link=false to capture any other object in its own '
                'right.',
            ) from error
        shape, shape_obj, is_global = _robot_link_subelement_shape(doc, info)
        if shape is None or shape_obj is None:
            real_link = doc.getObject(info['object'])
            leaves = (
                _subelement_path_summary(doc, real_link)
                if real_link is not None
                else 'the Real element of the link'
            )
            raise RuntimeError(
                f'Cannot read the geometry of "{ref}" (resolved to '
                f'"{info["object"]}.{info["subelement"]}" on the Real element '
                f'of link "{info.get("link", info["object"])}"): the path '
                'verified as a reference, but FreeCAD returned no shape for it. '
                f'Name a leaf shape object of the Real tree ({leaves}), not a '
                'container.',
            )
        # A ``getSubObject`` shape already carries the link placement.
        placed = (
            shape if is_global else _placed_subelement_shape(shape_obj, shape)
        )
    else:
        geom = _plain_subelement_geometry(doc, ref)
        if geom is None:
            # The first segment is not an ordinary object: the reference names
            # the Real element of a robot link after all.
            info = _select_link_subelement(doc, ref)
            shape = None
            shape_obj = None
            try:
                for entry in fcgui.Selection.getSelectionEx(doc.Name, 0):
                    subs = list(getattr(entry, 'SubObjects', []) or [])
                    if entry.ObjectName == info['object'] and subs:
                        shape, shape_obj = subs[0], entry.Object
                        break
            finally:
                fcgui.Selection.clearSelection()
            if shape is None or shape_obj is None:
                raise RuntimeError(
                    f'Cannot read the geometry of "{ref}" (resolved to '
                    f'"{info["object"]}.{info["subelement"]}").',
                )
            placed = _placed_subelement_shape(shape_obj, shape)
        else:
            return geom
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
    """Measure an exact distance between two subelements, or a radius; output in mm."""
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
    to the ``Group`` of its parent link or joint. The groups are walked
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


def _record_visibility(
    saved: dict[str, bool],
    changes: dict[str, bool],
) -> None:
    """Merge a helper's ``{name: visible_before}`` into the capture's record.

    A snapshot touches the same object several times: the focus helper may SHOW
    it, ``hide_objects`` may HIDE it again and ``keep_visible_objects`` may show
    it once more. Each helper reports the visibility it FOUND, so only the
    FIRST report describes the document; the later ones describe the state the
    capture itself produced. Merging them with ``dict.update`` let the last
    helper win, and an object the capture had shown and then hidden was
    restored as VISIBLE - the ``real_...`` element links of the chassis and the
    ``Chassis002`` gate it links to stayed drawn in the 3D view after a
    snapshot that used ``hide_objects`` for them.

    ``setdefault`` keeps the first (that is, the original) entry, which is what
    ``_restore_view_visibilities`` needs to put the document back exactly as it
    was.
    """
    for name, visible in changes.items():
        saved.setdefault(name, visible)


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


#: How many sampled pixels may differ between two renders of the same scene and
#: still count as "the same frame". Two renders of a finished scene are bit-exact
#: in practice; the allowance only absorbs anti-aliasing jitter, so a frame that
#: is still being drawn (a large missing region) is still rejected.
_FRAME_SETTLE_TOLERANCE = 4


def _sample_pixels(image: Any, step: int = 16) -> list[tuple[int, int, int]]:
    """Return the RGB values of a coarse grid of ``image`` pixels."""
    width = image.width()
    height = image.height()
    step_x = max(1, width // step)
    step_y = max(1, height // step)
    return [
        (
            image.pixelColor(x, y).red(),
            image.pixelColor(x, y).green(),
            image.pixelColor(x, y).blue(),
        )
        for y in range(0, height, step_y)
        for x in range(0, width, step_x)
    ]


def _frame_is_settled(
    view3d: Any,
    width: int,
    height: int,
    fmt: str,
    previous_path: str,
) -> bool:
    """Return ``True`` when a fresh render matches ``previous_path``.

    A flat frame (one uniform colour) is not the only unusable capture: the view
    can also be caught HALF DRAWN, with large flat regions where geometry is
    still missing. Such a frame has plenty of colour variation, so
    ``_is_blank_image`` accepts it, and the caller receives a picture with holes
    in it.

    A frame that is still being drawn differs from the frame drawn a moment ago.
    Rendering once more and comparing the two pictures therefore tells "the
    render loop has finished" from "the render loop is still catching up": only a
    pair that matches is handed to the caller.

    The pictures are compared PIXEL BY PIXEL, not as files: two PNGs of the same
    frame are not byte-identical, because the encoder may pick a different
    compression. Rendering to a temporary file keeps the capture untouched.
    """
    try:
        previous = QtGui.QImage(previous_path)
        if previous.isNull():
            return False
        fd, path = tempfile.mkstemp(suffix=f'.{fmt}')
        os.close(fd)
        try:
            view3d.saveImage(path, width, height, 'White')
            if not os.path.isfile(path) or os.path.getsize(path) == 0:
                return False
            fresh = QtGui.QImage(path)
            if fresh.isNull():
                return False
            if (fresh.width(), fresh.height()) != (
                previous.width(), previous.height(),
            ):
                return False
            left = _sample_pixels(previous)
            right = _sample_pixels(fresh)
            if len(left) != len(right):
                return False
            differing = sum(
                1
                for (r1, g1, b1), (r2, g2, b2) in zip(left, right)
                if max(abs(r1 - r2), abs(g1 - g2), abs(b1 - b2)) > 8
            )
            return differing <= _FRAME_SETTLE_TOLERANCE
        finally:
            try:
                os.remove(path)
            except OSError:
                pass
    except Exception:  # noqa: BLE001 - a check must never break a capture.
        return False


def _render_probe(view3d: Any, width: int, height: int, fmt: str) -> bool:
    """Render the view once and return ``True`` when the frame is not flat.

    Used to tell apart the two reasons a highlighted capture can come out
    blank: the scene has not been drawn yet (the probe is blank as well), or the
    temporary highlight copy makes the frame unrenderable (the probe is fine).
    The probe writes to its own temporary file, so it never interferes with the
    capture being taken.
    """
    fd, path = tempfile.mkstemp(suffix=f'.{fmt}')
    os.close(fd)
    try:
        view3d.saveImage(path, width, height, 'White')
        if not os.path.isfile(path) or os.path.getsize(path) == 0:
            return False
        return not _is_blank_image(path)
    except Exception:  # noqa: BLE001 - a probe must never break a capture.
        return False
    finally:
        try:
            os.remove(path)
        except OSError:
            pass


def _fit_camera_on_node(
    view3d: Any,
    node: Any,
    width: int,
    height: int,
) -> bool:
    """Fit the camera to a coin node's bounding box (best effort).

    The whole-object highlight draws a GHOST of the target: the object's own
    drawing is switched off, so there is nothing left in the scene for
    ``Std_ViewFitSelection`` to measure - its bounding box is empty and the
    camera stays wherever it was. The ghost node, on the other hand, carries the
    geometry in GLOBAL coordinates, so fitting IT frames exactly the green part
    that is in the picture. Same mechanism the joint-axis capture uses for its
    markers node.

    Returns ``True`` when the camera was moved.
    """
    camera = None
    try:
        camera = view3d.getCameraNode()
    except Exception:  # noqa: BLE001 - no camera, no fit.
        return False
    if camera is None or not hasattr(camera, 'viewAll') or node is None:
        return False
    viewport_region = None
    try:
        viewer = view3d.getViewer()
        render_manager = viewer.getSoRenderManager()
        viewport_region = render_manager.getViewportRegion()
    except Exception:  # noqa: BLE001 - API may differ.
        viewport_region = None
    if viewport_region is None:
        try:
            from pivy import coin

            viewport_region = coin.SbViewportRegion(width, height)
        except Exception:  # noqa: BLE001 - no pivy, no fit.
            return False
    try:
        camera.viewAll(node, viewport_region)
    except Exception:  # noqa: BLE001 - an empty box cannot be fitted.
        return False
    return True


#: Smallest gap (mm) left between the lens and the near clipping plane.
_CAMERA_NEAR_MIN_MM = 0.01
#: Safety factor for the far clipping plane: everything this much beyond the
#: farthest corner of the scene is still drawn.
_CAMERA_FAR_MARGIN = 2.0


def _scene_bounding_box(view3d: Any) -> Any:
    """Return the ``SbBox3f`` of everything the view draws, ``None`` on failure."""
    try:
        from pivy import coin
    except ImportError:  # pragma: no cover - pivy ships with FreeCAD.
        return None
    root = None
    for getter in ('getSceneGraph', 'graph'):
        try:
            candidate = getattr(view3d, getter)
            candidate = candidate() if callable(candidate) else candidate
        except Exception:  # noqa: BLE001 - API may differ.
            continue
        if candidate is not None:
            root = candidate
            break
    if root is None:
        try:
            root = view3d.getViewer().getSceneGraph()
        except Exception:  # noqa: BLE001 - canvas without a viewer.
            return None
    if root is None:
        return None
    region = None
    try:
        region = view3d.getViewer().getSoRenderManager().getViewportRegion()
    except Exception:  # noqa: BLE001 - older API, use a dummy region.
        region = None
    if region is None:
        region = coin.SbViewportRegion(1024, 768)
    try:
        action = coin.SoGetBoundingBoxAction(region)
        action.apply(root)
        box = action.getBoundingBox()
    except Exception:  # noqa: BLE001 - an unreadable graph has no box.
        return None
    try:
        empty = box is None or box.isEmpty()
    except Exception:  # noqa: BLE001
        return None
    return None if empty else box


def _relax_camera_clipping(view3d: Any) -> bool:
    """Widen the camera's near/far clipping planes to cover the whole scene.

    ``saveImage()`` renders exactly what the camera's frustum contains, so any
    geometry outside the clipping range is simply MISSING from the picture. That
    is not visible as a clipped edge but as a corner or a whole distant part
    that was "not drawn": a fit (``Std_ViewFit``, ``Std_ViewFitSelection`` or
    ``SoCamera.viewAll``) sets BOTH distances from the box it framed, so after a
    fit of a single object the far plane ends up inside the surrounding parts
    and their far corners come out empty.

    The planes are therefore computed from the box of everything on screen and
    from the camera's real position: ``near`` sits halfway between the lens and
    the nearest geometry (never closer than ``_CAMERA_NEAR_MIN_MM``), so nothing
    in front of the camera can be cut, and ``far`` reaches
    ``_CAMERA_FAR_MARGIN`` times past the farthest corner. The range is
    deliberately not opened to infinity: a huge far/near ratio destroys the
    depth buffer's precision and the parts start to interleave.

    Returns ``True`` when the camera was changed.
    """
    try:
        camera = view3d.getCameraNode()
    except Exception:  # noqa: BLE001 - no camera, nothing to relax.
        return False
    if camera is None:
        return False
    box = _scene_bounding_box(view3d)
    if box is None:
        return False
    try:
        size = box.getSize()
        center = box.getCenter()
        position = camera.position.getValue()
    except Exception:  # noqa: BLE001 - an unreadable box or camera.
        return False
    span = (
        float(size[0]) ** 2 + float(size[1]) ** 2 + float(size[2]) ** 2
    ) ** 0.5
    if span <= 0.0:
        return False
    # Distance from the lens to the centre of everything on screen, so the near
    # plane can be placed in front of the NEAREST geometry (centre minus half
    # the diagonal) instead of the generic one the fit left behind.
    distance = (
        (float(position[0]) - float(center[0])) ** 2
        + (float(position[1]) - float(center[1])) ** 2
        + (float(position[2]) - float(center[2])) ** 2
    ) ** 0.5
    if 'Orthographic' in type(camera).__name__:
        # An orthographic camera measures its clipping range ALONG the view
        # direction with the origin at the lens, and FreeCAD keeps that origin
        # inside the scene (``nearDistance`` is a small negative value). A
        # positive near plane would therefore cut away everything between the
        # lens and the plane, so the range is made SYMMETRIC and wide enough to
        # contain every corner on both sides of the camera.
        half = (distance + 0.5 * span) * _CAMERA_FAR_MARGIN
        near = -half
        far = half
    else:
        near = max(_CAMERA_NEAR_MIN_MM, (distance - 0.5 * span) * 0.5)
        far = max(near * 10.0, (distance + 0.5 * span) * _CAMERA_FAR_MARGIN)
    changed = False
    try:
        camera.nearDistance.setValue(near)
        camera.farDistance.setValue(far)
        changed = True
    except Exception:  # noqa: BLE001 - a camera without clipping planes.
        return False
    return changed


def _node_diagonal(node: Any) -> float:
    """Return the diagonal (mm) of a coin node's bounding box, 0 when empty."""
    from pivy import coin

    try:
        action = coin.SoGetBoundingBoxAction(coin.SbViewportRegion(1024, 768))
        action.apply(node)
        box = action.getBoundingBox()
        if box.isEmpty():
            return 0.0
        size = box.getSize()
        return float(
            (size[0] * size[0] + size[1] * size[1] + size[2] * size[2]) ** 0.5,
        )
    except Exception:  # noqa: BLE001 - an unreadable node is an empty node.
        return 0.0


def _document_visibility_node(node: Any) -> Any:
    """Return the child of a view provider's ``RootNode`` that carries geometry.

    A document object's view provider keeps its drawing in a ``switch`` root
    (``RootNode``): the object's own geometry is one child, the selection outline
    another, and an ``App::Link`` with ``ShowElement`` keeps its whole element
    tree in yet another. The child with the LARGEST bounding box is the one that
    draws the part, so that is the node to fit the camera to.

    The child is only MEASURED, the switch is never re-configured to find it.
    ``SoSwitch.whichChild`` draws one child when it is ``>= 0``, ALL of them with
    ``-1`` (``SO_SWITCH_ALL``), NOTHING with ``-2`` (``SO_SWITCH_NONE``) and
    inherits with ``-3``: forcing "no child" on a link's ELEMENT switch (its
    ``ShowElement`` drawing) left the link blank, the fit then measured an empty
    box and every capture of the link failed as "never rendered a complete
    frame".

    The node is returned in the object's LOCAL space - it sits below the object's
    placement transform. That is fine for an object whose placement is the
    identity, but it is the reason ``_capture_fit_box_node`` exists: a node below
    a real transform must never be the fit reference.
    """
    root = getattr(node, 'RootNode', None)
    if root is None:
        return None
    try:
        children = list(getattr(root, 'getChildren', lambda: [])() or [])
    except Exception:  # noqa: BLE001 - a node without children.
        return root
    best: Any = None
    best_diagonal = 0.0
    for child in children:
        diagonal = _node_diagonal(child)
        if diagonal > best_diagonal:
            best = child
            best_diagonal = diagonal
    return best if best is not None else root


def _capture_fit_node(obj: Optional[fc.DocumentObject]) -> Any:
    """Return the coin node to fit the camera to for an isolated capture.

    Fitting a SELECTION is what the capture used before, and it has two
    drawbacks: the selected object is drawn in the theme's selection colour (the
    part came back tinted blue), and a ``Cross::Link`` container measures its
    whole expanded source tree instead of the shape it draws (the part was
    framed far too small and off centre).

    The object's own coin node has neither problem: it is exactly the drawing
    that will be photographed, and it does not touch the selection. It has one
    drawback, which ``_capture_fit_box_node`` fixes and which is why that
    function is tried FIRST: ``SoCamera.viewAll`` measures a node in the node's
    OWN space, so a node that hangs below a transform is fitted in the wrong
    place (see ``_capture_fit_box_node``).

    ``None`` means there is no node to fit and the caller falls back to the
    selection.
    """
    if obj is None:
        return None
    # A node built from the object's GLOBAL shape is tried FIRST: the object's
    # own node lives under its placement, and ``viewAll`` would measure it in
    # the wrong place (see ``_capture_fit_box_node``).
    box_node = _capture_fit_box_node(obj)
    if box_node is not None:
        return box_node
    vobj = getattr(obj, 'ViewObject', None)
    if vobj is None:
        return None
    try:
        if not getattr(vobj, 'Visibility', False):
            return None
    except Exception:  # noqa: BLE001 - no visibility flag, try anyway.
        pass
    node = _document_visibility_node(vobj)
    # An EMPTY node makes the fit a no-op: the camera stays wherever it was and
    # the part comes out tiny, off centre or missing. ``None`` sends the caller
    # back to the selection, which has a box whenever the target is on screen.
    if node is None or _node_diagonal(node) <= 0.0:
        return None
    return node


#: Smallest half extent (mm) of the box node ``_capture_fit_box_node`` builds.
#: A flat part (a plate, a gasket) has a zero-thickness bounding box on one axis;
#: a zero-sized box collapses to a point and the fit becomes a no-op.
_FIT_BOX_MIN_HALF_MM = 0.5


def _capture_fit_box_node(obj: Optional[fc.DocumentObject]) -> Any:
    """Return a detached coin node bounding exactly ``obj``'s GLOBAL shape.

    Fitting the object's OWN view-provider node is wrong whenever that node sits
    below a transform, and every robot link does: the link's drawing hangs inside
    its view provider under the link's placement, and ``SoCamera.viewAll``
    measures a node in the node's OWN space because the transforms of its parents
    are simply not applied. The box was therefore measured around the origin
    while the part was somewhere else in the scene, the camera was parked away
    from it, the picture came out as a flat background and the capture died with
    "did not render a complete frame" - while the same object captured WITHOUT
    isolation worked, because that path fits the whole scene.

    The shape of the target is already placed (``Shape`` carries the object's own
    ``Placement``) and ``_ancestor_placement`` adds the ancestors, so the box
    built here lives in the SAME space the camera works in. It is a plain
    translated and scaled cube, the smallest node ``SoGetBoundingBoxAction`` can
    measure exactly; it is NEVER added to a scene graph and therefore never
    drawn.

    Returns ``None`` when the object has no usable shape (a joint, a link without
    Real geometry): the caller then falls back to the coin node / the selection.
    """
    if obj is None:
        return None
    try:
        shape_obj = _resolve_shape_object(obj)
    except Exception:  # noqa: BLE001 - no shape, no box.
        return None
    if shape_obj is None:
        return None
    try:
        box = shape_obj.Shape.BoundBox
    except Exception:  # noqa: BLE001 - an unreadable shape is no reference.
        return None
    if box is None or not box.isValid() or box.DiagonalLength <= 0.0:
        return None
    ancestor = _ancestor_placement(shape_obj)
    corners = [
        ancestor.multVec(fc.Vector(x, y, z))
        for x in (box.XMin, box.XMax)
        for y in (box.YMin, box.YMax)
        for z in (box.ZMin, box.ZMax)
    ]
    xs = [corner.x for corner in corners]
    ys = [corner.y for corner in corners]
    zs = [corner.z for corner in corners]
    center = fc.Vector(
        (min(xs) + max(xs)) * 0.5,
        (min(ys) + max(ys)) * 0.5,
        (min(zs) + max(zs)) * 0.5,
    )
    half = [
        max((max(values) - min(values)) * 0.5, _FIT_BOX_MIN_HALF_MM)
        for values in (xs, ys, zs)
    ]
    try:
        from pivy import coin

        separator = coin.SoSeparator()
        translation = coin.SoTranslation()
        translation.translation.setValue(center.x, center.y, center.z)
        # ``SoCube`` spans [-1, 1] on every axis, so the scale factors ARE the
        # half extents of the box.
        scaling = coin.SoScale()
        scaling.scaleFactor.setValue(half[0], half[1], half[2])
        separator.addChild(translation)
        separator.addChild(scaling)
        separator.addChild(coin.SoCube())
    except Exception:  # noqa: BLE001 - no pivy, no box node.
        return None
    return separator


def _kick_view_redraw(
    view3d: Any,
    fitted_to_selection: bool,
    fit_node: Any = None,
    width: int = 1024,
    height: int = 768,
    refit: bool = True,
) -> None:
    """Force the 3D view to render again (best effort).

    ``fcgui.updateGui()`` alone does NOT always wake the 3D view up: the view
    runs its own render loop, and when the GUI has been idle for a while the
    offscreen buffer ``saveImage()`` reads is left empty, so every attempt
    returns one flat colour. Re-running the tool by hand always cured it, and
    the reason is that a new call re-issues the view command the capture starts
    with - a command that goes through the GUI's own command queue and therefore
    really redraws the view.

    This does exactly that on the already configured camera:

    - ``ViewSelection`` refits the CURRENT selection, so the framing the capture
      computed is reproduced (not replaced by a fit of the whole scene);
    - a fit does not rotate the camera, so the requested side is preserved;
    - ``updateGui()`` and an event pump follow, so the render loop gets the CPU
      time to finish the frame.

    ``fit_node`` overrides that: when it is given, the camera is fitted to that
    coin node instead of to the selection. The whole-object highlight needs it,
    because it hides the target's own drawing and keeps only the ghost - a
    selection of a hidden object has an empty bounding box, and the fit would
    silently leave the camera where it was (the part ended up cut off at the
    edge of the frame).

    ``refit`` switches the fit itself OFF and leaves ONLY the redraw. That is
    what a sub-element capture needs: it has already placed the camera on the
    element (``_frame_camera_on_subelement``), and ANY fit here replaces that
    placement with a fit of something else - ``ViewFit`` reframes the whole
    scene and ``ViewSelection`` reframes the owning object - so the element
    drops back to a few pixels and its highlight is invisible, while the rest
    of the capture is perfectly fine and therefore never retried. A
    non-isolated sub-element capture was exactly this case: the green mark was
    drawn but covered 4 pixels, and the frame was byte-identical to a plain
    capture of the same scene. The camera was just MOVED by the sub-element
    framing, so the view already has a reason to render and the redraw below
    is enough to wake it.

    Used before the first ``saveImage()`` and again before every retry.
    """
    try:
        fcgui.updateGui()
    except Exception:  # noqa: BLE001 - best effort redraw.
        pass
    if refit and not (
        fit_node is not None
        and _fit_camera_on_node(view3d, fit_node, width, height)
    ):
        try:
            fcgui.SendMsgToActiveView(
                'ViewSelection' if fitted_to_selection else 'ViewFit',
            )
        except Exception:  # noqa: BLE001 - no GUI document, or no view.
            pass
    _pump_events(_SNAPSHOT_ZOOM_SETTLE_S)
    QtGui.QApplication.processEvents()


def _restore_capture_framing(
    view3d: Any,
    view_name: str,
    subelement_point: Optional[Any],
    subelement_geom: dict[str, Any],
    gap: float,
) -> None:
    """Re-apply the framing a sub-element capture computed for itself.

    A retry re-issues a fit, and a fit frames the SELECTION. For a sub-element
    capture that selection is the whole owning object, so the fit throws away
    the close-up the capture computed for the face/edge/vertex and the picture
    comes out as a zoomed-out view of the whole part. The side and the
    sub-element framing are therefore applied again after such a retry, so the
    frame that finally renders is the one that was asked for.

    Does nothing for a capture without a sub-element (``subelement_point`` is
    ``None``): those are framed by the fit itself.
    """
    if subelement_point is None:
        return
    _apply_view_orientation(view3d, view_name)
    _frame_camera_on_subelement(
        view3d,
        subelement_point,
        subelement_geom.get('shape'),
        gap,
    )
    _pump_events(_SNAPSHOT_VIEW_SETTLE_S)


def _snapshot_content_blocks(
    width: int,
    height: int,
    format: str,
    data: bytes,
    view_name: str = 'isometric',
    note: str = '',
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
    header = f'3D view snapshot ({view_name}): {width}x{height} {format} ({mime}).'
    if note:
        # The picture is real but an expected part of it is missing (the
        # highlight could not be drawn): saying so in the same text block keeps
        # the caller from reading the plain picture as a highlighted one.
        header = f'{header} {note}'
    return [
        TextContent(
            type='text',
            text=header,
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


def _owning_body(obj: fc.DocumentObject) -> Optional[fc.DocumentObject]:
    """Return the ``PartDesign::Body`` that owns ``obj`` as a build-chain feature.

    A ``PartDesign::Pad``/``Pocket``/``Fillet`` also has a ``Shape`` of its own:
    showing it by hand draws that INTERMEDIATE shape on top of the finished
    part. A body therefore draws through its ``Tip`` only, and every object that
    is a feature of a body has to be treated as "owned" — never made visible by
    the snapshot machinery. ``None`` means ``obj`` is not a feature of a body.
    """
    stack = list(getattr(obj, 'InList', []) or [])
    seen: set[int] = set()
    while stack:
        parent = stack.pop()
        if id(parent) in seen:
            continue
        seen.add(id(parent))
        if getattr(parent, 'TypeId', '') == 'PartDesign::Body':
            return parent
        stack.extend(list(getattr(parent, 'InList', []) or []))
    return None


def _is_freecad_link(obj: fc.DocumentObject) -> bool:
    """Return True for an ``App::Link`` (an object with a ``LinkedObject``)."""
    return 'LinkedObject' in list(getattr(obj, 'PropertiesList', []) or [])


#: An ``Origin`` and the datum features it carries: coloured planes, axes and
#: points. They are pure construction helpers and must never appear in a
#: capture — they are not part of the part, and their bounding box skews the
#: fitted frame badly (a body origin sits in the middle of the part, an imported
#: ``App::Part`` origin far outside it).
_ORIGIN_TYPE_IDS = frozenset({
    'App::Origin',
    'App::Plane',
    'App::Line',
    'App::Point',
    'PartDesign::Plane',
    'PartDesign::Line',
    'PartDesign::Point',
    'PartDesign::CoordinateSystem',
})


def _is_origin_object(obj: fc.DocumentObject) -> bool:
    """Return True for an ``Origin`` and its datum planes, axes and points."""
    return getattr(obj, 'TypeId', '') in _ORIGIN_TYPE_IDS


def _capture_display_chain(target: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the objects that actually DRAW ``target``'s geometry.

    The chain starts at the target and follows its containers (``Group``) plus
    the links a ``Cross::Link`` points at (``Real``/``Visual``), because such a
    link is only a container. Two kinds of object are deliberately NOT part of
    the chain:

    - a build-chain feature of a body (see ``_owning_body``) — showing one
      draws its own intermediate shape over the finished part, which is exactly
      what makes a capture look like a half-built part;
    - an ``Origin`` and its datum planes, axes and points (see
      ``_is_origin_object``) — they are construction helpers, not part of the
      part, and an imported ``App::Part`` carries them right next to the solids.

    The EXPANDED SOURCE SUBTREE of an ``App::Link`` IS walked: with
    ``ShowElement`` FreeCAD fills the link's ``Group`` with the element tree it
    points at, and for an imported part those element objects (``App::Part`` →
    ``Part::Feature`` solids) are what actually DRAW — such a part has no body
    and no ``Tip`` at all, so skipping the ``Group`` left an isolated capture of
    the link completely EMPTY. The link's own ``LinkedObject`` is not added, so
    the source itself is never drawn a second time.
    """
    # Capturing ONE feature of a body still has to show the WHOLE part: the
    # capture is about the geometry the user sees, and a feature alone is an
    # intermediate state of it. The owning body is the root then.
    found: list[fc.DocumentObject] = []
    seen: set[int] = set()
    stack = [_owning_body(target) or target]
    while stack:
        obj = stack.pop()
        if id(obj) in seen:
            continue
        seen.add(id(obj))
        if getattr(obj, 'ViewObject', None) is None:
            continue
        if _is_origin_object(obj):
            # An origin/datum is never part of the part, see `_ORIGIN_TYPE_IDS`.
            continue
        if _owning_body(obj) is not None:
            # A feature of a body: the body's Tip is what draws, never the
            # feature itself.
            continue
        found.append(obj)
        if _is_freecad_link(obj) and _linked_tips(obj):
            # The link resolves a body's Tip, which is the drawing the capture
            # shows (see ``_linked_tips``). Its expanded source would only draw a
            # SECOND copy of that body.
            continue
        # No body behind the link (an imported ``App::Part`` has no ``Tip``): its
        # element objects under ``Group`` ARE the drawing, so they are kept.
        stack.extend(list(getattr(obj, 'Group', []) or []))
        if not _is_freecad_link(obj):
            stack.extend(_linked_objects(obj))
    return found


def _linked_tips(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the ``Tip`` of every body ``obj`` links to, through any wrapper.

    A link to a ``PartDesign::Body`` draws that body's build chain through its
    ``Tip`` (``ShowElement``): with the tip hidden the link falls back to the
    FIRST feature of the chain, so a capture of the link shows a half-built
    part.

    The body is often behind wrappers — a ``real_...`` link points at an
    ``App::Part`` whose ``Group`` holds the inner link, which in turn points at
    the body — so the wrapper chain is followed through both ``Group`` and the
    link properties until a ``Tip`` (or a bare body) is found.

    The SOURCE object itself is deliberately not returned: a link already draws
    the shape it points at, so showing the source draws a second copy, and an
    imported source (``App::Part`` with an origin and datum planes) brings its
    coloured planes into the frame. Only the tip of a source BODY is needed, and
    that is reported even when the source body itself stays hidden.
    """
    tips: list[fc.DocumentObject] = []
    seen: set[int] = set()
    stack = list(_linked_objects(obj))
    while stack:
        linked = stack.pop()
        if linked is None:
            continue
        marker = id(linked)
        if marker in seen:
            continue
        seen.add(marker)
        tip = getattr(linked, 'Tip', None)
        if tip is not None:
            tips.append(tip)
            continue
        if getattr(linked, 'TypeId', '') == 'PartDesign::Body':
            tips.append(linked)
            continue
        # Not a body yet: keep unwrapping the containers and links in between.
        stack.extend(_linked_objects(linked))
        stack.extend(list(getattr(linked, 'Group', []) or []))
    return tips


def _capture_display_bodies(target: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the ``PartDesign::Body`` objects that draw ``target``'s geometry.

    A body is found through its own chain (a captured body), through the
    features a link references (``showElement`` links expose the source features
    as their ``Group``) and through the source of every link in the chain.
    """
    bodies: list[fc.DocumentObject] = []
    for obj in _capture_display_chain(target):
        candidates = [
            obj,
            *list(getattr(obj, 'Group', []) or []),
            *_linked_objects(obj),
            *_linked_tips(obj),
        ]
        if _is_freecad_link(obj):
            linked = getattr(obj, 'LinkedObject', None)
            candidates.extend(linked if isinstance(linked, list) else [linked])
        for candidate in candidates:
            if candidate is None:
                continue
            if getattr(candidate, 'TypeId', '') == 'PartDesign::Body' or (
                getattr(candidate, 'Tip', None) is not None
            ):
                body = candidate
            else:
                body = _owning_body(candidate)
            if body is not None and not any(body is seen for seen in bodies):
                bodies.append(body)
    return bodies


def _keep_visible_tree(target: fc.DocumentObject) -> set[str]:
    """Return the Names that must stay visible together with ``target``.

    Hiding "everything but the part" must not break a part that is a container:
    an ``Std_Part``/``Cross::Link`` has its geometry in children, so the whole
    subtree below the target stays visible, and so do the parents that carry its
    placement. Only unrelated objects are hidden.

    An ``Origin`` and the datum planes, axes and points it carries are never
    kept: they are construction helpers, not part of the part, and an imported
    ``App::Part`` origin sits far outside the part and skews the fitted camera.

    The SOURCE of a link IS kept. FreeCAD fills the ``Group`` of an ``App::Link``
    with the element tree it points at (``App::Part`` → ``Part::Feature`` solids
    for an imported part), and those element objects are what actually DRAW the
    link's geometry: such a part has no body and no ``Tip``, so hiding its
    elements left an isolated capture of the link totally EMPTY. A container also
    GATES its children, so the ``App::Part`` that holds the solids has to stay
    visible too. The ``Tip`` of a linked body is kept as well (see
    ``_linked_tips``), because that flag is what makes the link resolve the
    FINISHED part instead of the first chain feature.
    """
    keep: set[str] = set()
    # Descendants (Group / Link structure) of the target.
    stack = [target]
    while stack:
        obj = stack.pop()
        if obj is None or _is_origin_object(obj):
            # An origin/datum is never part of the part: keeping it visible puts
            # coloured planes in the frame and skews the fitted camera.
            continue
        name = getattr(obj, 'Name', '')
        if not name or name in keep:
            continue
        keep.add(name)
        # A link that resolves a body's ``Tip`` draws through that tip only, so
        # its expanded source is not walked (see ``_capture_display_chain``). A
        # link to an imported part has no tip: its element children under
        # ``Group`` are the drawing and have to stay visible.
        if not (_is_freecad_link(obj) and _linked_tips(obj)):
            stack.extend(list(getattr(obj, 'Group', []) or []))
        # ``OutList`` is the dependency walk (a feature's base, a link's source).
        # For a tip-resolving link the same objects are already skipped through
        # ``_linked_tips`` below, so only the others are followed.
        stack.extend(list(getattr(obj, 'OutList', []) or []))
        # A link's reference is not always an ``OutList`` dependency: the tip of
        # a linked body is reached only through the link property. The source
        # object itself is NOT kept visible, see the docstring.
        for tip in _linked_tips(obj):
            if not _is_origin_object(tip):
                keep.add(getattr(tip, 'Name', ''))
    # Containers gate what is inside them, and for an imported part the gate is
    # NOT always above the target: the elements a link is expanded to
    # (``RS002.Group`` → ``_02_3D...``) also live in the source part
    # (``RS02.Group``), and while ``RS02`` is hidden those elements are not drawn
    # however visible they are (see ``_capture_visibility_objects``). So every
    # container of every object that draws the target stays visible. Unrelated
    # ``InList`` entries are skipped: a robot lists all of its links, and keeping
    # those would show the whole robot in an isolated capture of one link.
    for item in _capture_visibility_objects(target):
        item_name = getattr(item, 'Name', '')
        if item_name:
            keep.add(item_name)
    return keep


def _hide_snapshot_objects(
    doc: fc.Document,
    objects: list[fc.DocumentObject],
    keep: Optional[set[str]] = None,
) -> dict[str, bool]:
    """Hide ``objects`` for the capture and return the saved visibility.

    Only objects that are currently visible are touched, so the returned
    ``{name: True}`` mapping is exactly the set that
    ``_restore_view_visibilities`` has to show again. ``keep`` names objects
    that must NOT be hidden (the focus and the ``keep_visible_objects`` list),
    so an explicit hide list can never remove the part being photographed.

    The hide acts on what DRAWS the named object (see ``_snapshot_hide_targets``),
    not on the name alone: a ``Cross::Link`` and an ``App::Part`` are
    containers, and a non-isolated capture shows every link through its
    ``real_...`` elements, so hiding e.g. the chassis container left its solids
    on screen — drawn by the wheel links that point into the same source part.
    Hiding the container, the ``Tip`` it draws through and the tips of the links
    that reach it removes the geometry as the caller asked. The object stays
    visible when it belongs to the focus tree in ``keep``.
    """
    keep = keep or set()
    hidden: dict[str, bool] = {}
    for obj in objects:
        if not getattr(obj, 'Name', ''):
            continue
        # The drawing objects of an explicitly named keep object stay visible,
        # otherwise hiding a container would still blank the captured part.
        for target in _snapshot_hide_targets([obj]):
            target_name = getattr(target, 'Name', '')
            if not target_name or target_name in keep:
                continue
            vobj = getattr(target, 'ViewObject', None)
            if vobj is None or not getattr(vobj, 'Visibility', False):
                continue
            hidden[target_name] = True
            vobj.Visibility = False
    return hidden


def _container_ancestors(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the CONTAINERS that gate ``obj``'s drawing, outermost last.

    A container GATES what is inside it: an ``App::Part``/``App::Link`` that is
    hidden draws none of its children, however visible those children are. This
    is visible in an imported STEP link: the wheel's ``Part::Feature`` solids
    report ``Visibility=True`` but nothing is drawn, because the chain that owns
    them (``App::Part`` → ``App::Link`` → ``Cross::Link`` → robot part group) is
    hidden. An isolated capture then came out blank and failed as "did not
    render a complete frame", which looked like a missing ``Tip`` but was the
    gate above it.

    The walk climbs only through the door that actually OWNS ``obj``:

    - a container that lists it in ``Group`` (how an ``App::Part`` holds its
      elements, and how a ``Cross::Link`` holds its ``real_...`` elements);
    - a container that lists it in ``LinkedObject`` (an ``App::Link`` draws the
      linked object through itself, so the link gates it).

    ``Real``/``Visual`` are NOT followed: those name the SHARED source a link
    draws, not a gate. Following them would mark the source part as a container
    and, worse, show it - which draws a second copy of the part.

    An object can have SEVERAL owners (``RS002`` is in the ``Group`` of both
    ``RS001`` and ``real_l_RS001_``), so the walk is a breadth-first climb over
    all of them, not a single-parent chain. Unrelated ``InList`` entries are
    ignored: a joint lists the links it drives, and a robot lists all of its
    links - neither owns the part, and showing a sibling link would drag it into
    the frame.
    """
    ancestors: list[fc.DocumentObject] = []
    seen = {id(obj)}
    queue: list[fc.DocumentObject] = [obj]
    while queue:
        current = queue.pop(0)
        for candidate in _container_owners(current):
            if id(candidate) in seen:
                continue
            seen.add(id(candidate))
            ancestors.append(candidate)
            queue.append(candidate)
    return ancestors


def _container_owners(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the containers that directly OWN ``obj`` (see ``_container_ancestors``).

    ``getParentGroup`` answers for an ``App::Part`` child, but it reports
    nothing for an element that sits in the ``Group`` of a Link or for an
    ``App::Link`` used as a nested element, so the ``InList`` is inspected as
    well. Only ``Group`` and ``LinkedObject`` count as ownership: they are what
    decides whether the owner draws the object.
    """
    owners: list[fc.DocumentObject] = []
    seen: set[int] = set()
    try:
        parent = obj.getParentGroup()
    except Exception:  # noqa: BLE001 - not every object type has one.
        parent = None
    if parent is not None:
        owners.append(parent)
        seen.add(id(parent))
    for candidate in list(getattr(obj, 'InList', []) or []):
        if id(candidate) in seen:
            continue
        if _container_holds(candidate, obj):
            owners.append(candidate)
            seen.add(id(candidate))
    return owners


def _container_holds(container: fc.DocumentObject, obj: fc.DocumentObject) -> bool:
    """Return True when ``container`` draws ``obj`` as one of its own children."""
    try:
        group = getattr(container, 'Group', None)
    except Exception:  # noqa: BLE001
        group = None
    for item in list(group or []):
        if item is obj:
            return True
    try:
        linked = getattr(container, 'LinkedObject', None)
    except Exception:  # noqa: BLE001
        linked = None
    linked_items = linked if isinstance(linked, list) else [linked]
    return any(item is obj for item in linked_items if item is not None)


def _capture_visibility_objects(
    target: fc.DocumentObject,
) -> list[fc.DocumentObject]:
    """Return every object that must be VISIBLE for ``target`` to draw at all.

    The display chain of the target (``_capture_display_chain``) is not enough.
    A container GATES what is inside it, and in an imported part that gate is
    not always ABOVE the target: the elements a link is expanded to
    (``RS002.Group`` → ``_02_3D...``) ALSO live in the source part
    (``RS02.Group``), and while ``RS02`` is hidden the elements it owns are not
    drawn however visible they are. An isolated capture of the link then came
    out completely blank, and a sub-element capture failed the same way: every
    object of the path ``real_l_RS001_.RS002.RS02.Face1`` reported
    ``Visibility=True`` while ``RS02`` - the only gate left closed - hid the
    drawing.

    So the containers of EVERY object of the display chain are added as well
    (see ``_container_ancestors``), not just the containers of the target.
    Origins and datum features are never added: they are construction helpers,
    and an imported ``App::Part`` origin sits far outside the part and skews the
    fitted camera.
    """
    found: list[fc.DocumentObject] = []
    seen: set[int] = set()

    def _add(item: Optional[fc.DocumentObject]) -> None:
        if item is None or id(item) in seen:
            return
        if _is_origin_object(item) or getattr(item, 'ViewObject', None) is None:
            return
        seen.add(id(item))
        found.append(item)

    for obj in _capture_display_chain(target):
        _add(obj)
        for ancestor in _container_ancestors(obj):
            _add(ancestor)
    return found


def _show_capture_target(target: fc.DocumentObject) -> dict[str, bool]:
    """Make ``target`` and the tree that carries its geometry visible.

    A snapshot of an object the user had HIDDEN must still show that object:
    the capture is about it. A container draws nothing without its children and
    a body draws nothing without its ``Tip``, so the display chain of the
    target (``Group`` plus the objects a link points at, see
    ``_capture_display_chain``) is shown together with every ``Tip`` in it.

    The CONTAINERS of the target and of every object that draws it are shown as
    well (see ``_capture_visibility_objects``): a hidden container draws none of
    its children, so without them a perfectly visible part produced a blank
    frame. The gate is not always above the target — a link's expanded elements
    also live in the source part, which hides them while it is hidden.

    Features of a body are NOT shown: each of them carries its own intermediate
    shape, so showing them draws the inside of the finished part (see
    ``_owning_body``). For the same reason a display-chain feature that happens
    to be visible is hidden for the capture and restored afterwards.

    The returned ``{name: visible_before}`` mapping is fed to
    ``_restore_view_visibilities`` in the ``finally`` block, so the document
    looks exactly as before the snapshot.
    """
    saved = _show_snapshot_objects(_capture_visibility_objects(target))
    # ``_show_snapshot_objects`` returns ``{name: False}`` for what it showed.
    # A container it found already visible is not in the mapping, which is
    # correct: nothing has to be restored for it.
    return saved


def _snapshot_draw_objects(
    objects: list[fc.DocumentObject],
) -> list[fc.DocumentObject]:
    """Return the objects that have to carry the drawing of ``objects``.

    The list is what a snapshot has to turn ON (``_show_snapshot_objects``) and
    what ``hide_objects`` has to turn OFF (``_hide_snapshot_objects``): in both
    cases the named object is only a container, so acting on the name alone
    either draws nothing (a body without its ``Tip``, a link whose elements stay
    hidden) or hides nothing (a hidden chassis container still had its solids
    drawn through the wheel links that point into it).

    Per object the drawing is:

    - the object itself, or the ``PartDesign::Body`` that owns it when it is a
      build-chain feature — the body's ``Tip`` draws the finished part, the
      feature only its intermediate shape;
    - the ``Tip`` of that body, because a body draws nothing without it;
    - the ``Tip`` of every body behind a link (``_linked_tips``), because a
      link to a body with ``ShowElement`` draws its chain through that tip, and
      with the tip hidden it falls back to the FIRST feature — the captured
      part then looked half built. The SOURCE object of the link is never added:
      the link already draws the shape it points at, so showing the source
      would draw a second copy (and an imported source brings its coloured
      origin planes into the frame).
    """
    targets: list[fc.DocumentObject] = []

    def _add(item: Optional[fc.DocumentObject]) -> None:
        if item is None or any(item is seen for seen in targets):
            return
        targets.append(item)

    for obj in objects:
        body = _owning_body(obj)
        _add(obj if body is None else body)
        body_or_obj = body or obj
        _add(getattr(body_or_obj, 'Tip', None))
        for tip in _linked_tips(obj):
            body = _owning_body(tip) or (
                tip if getattr(tip, 'TypeId', '') == 'PartDesign::Body' else None
            )
            if body is not None:
                # A body draws through its tip, so the body has to be shown for
                # the tip to be displayed at all. The tip FEATURE itself is not
                # touched: it carries its own intermediate shape.
                _add(body)
                _add(getattr(body, 'Tip', None))
            elif not _is_origin_object(tip):
                _add(tip)
    return targets


def _snapshot_hide_targets(
    objects: list[fc.DocumentObject],
) -> list[fc.DocumentObject]:
    """Return every object that has to be HIDDEN to remove ``objects``.

    ``_snapshot_draw_objects`` answers "what makes this draw", which is the
    right question when something has to be SHOWN. It is the wrong answer for
    ``hide_objects``: closing the ``Visibility`` of a container does not blank
    an imported part, because its leaf ``Part::Feature`` solids are drawn on
    their own. The whole wheel chain of this document is exactly that case —
    ``real_l_RS001_`` (``App::Link``) → ``RS001``/``RS002``/``RS02``
    (``App::Part``/``App::Link``) → ``_02_3D_20211009_1__stp`` → … → the solids.
    Such a part has NO ``PartDesign::Body`` and NO ``Tip``, so
    ``_snapshot_draw_objects`` returns only the named container and the four
    wheels stayed on screen whatever the caller hid.

    Two independent drawings have to be closed for one part, and the walk
    follows BOTH, because a single one leaves the part on screen:

    - ``Group`` is the expanded element tree of a container (``Cross::Link`` →
      its ``real_...`` element links → the ``App::Part`` → the imported tree);
    - ``LinkedObject`` is the solid an ``App::Link`` aliases, and ``Group`` does
      not contain it. ``WebHoles002`` (``App::Link``) has no ``Group`` at all and
      reaches its geometry only through ``LinkedObject`` → ``WebHoles``
      (``Part::Cut``). Walking ``Group`` alone therefore missed the source, while
      the SOURCE itself is also drawn on its own — so hiding either name blanked
      nothing, and only hiding both at once removed the wheel. That is the bug
      this walk exists to avoid: every copy of the same geometry has to be
      hidden, and they are reached through different properties.

    ``LinkedObject`` is read by NAME and not through ``_linked_objects``: a link
    that was made relative (``adjustRelativeLinks``, which is what a robot link
    element goes through) stores it as an ``App::PropertyXLink``, a type the
    generic property whitelist does not cover — the reference would then be
    silently skipped and the source left on screen. ``_linked_tips`` and
    ``_container_holds`` read it the same way for the same reason.

    Hiding (unlike showing) can never draw a second copy, so descending the
    expanded element tree of a link is safe; the depth is bounded by the
    document (relationships form a DAG, guarded by identity), so the walk cannot
    loop. A link inside the walk still resolves through
    ``_snapshot_draw_objects``, so a body behind it is hidden through its own
    ``Tip`` as well.

    Origins and datum features are skipped: they carry no geometry worth
    hiding, and a datum plane left visible would put a coloured plane in an
    isolated frame. Features of a body are kept out for the same reason — a
    body draws through its ``Tip``, not through them.
    """
    targets: list[fc.DocumentObject] = []

    def _add(item: Optional[fc.DocumentObject]) -> None:
        if item is None or not getattr(item, 'Name', ''):
            return
        if _is_origin_object(item) or getattr(item, 'ViewObject', None) is None:
            return
        if any(item is seen for seen in targets):
            return
        targets.append(item)

    for obj in objects:
        for item in _snapshot_draw_objects([obj]):
            _add(item)
        # Walk BOTH the expanded ``Group`` subtree and the ``LinkedObject`` of
        # every link down to the drawing leaves: a part is drawn through its
        # element tree AND through the raw source it aliases, so both copies
        # have to be closed.
        seen: set[int] = {id(obj)}
        stack: list[fc.DocumentObject] = list(getattr(obj, 'Group', []) or [])
        stack.extend(_drawing_children(obj))
        while stack:
            child = stack.pop()
            if child is None:
                continue
            marker = id(child)
            if marker in seen:
                continue
            seen.add(marker)
            if _is_origin_object(child):
                continue
            _add(child)
            for item in _snapshot_draw_objects([child]):
                _add(item)
            stack.extend(list(getattr(child, 'Group', []) or []))
            stack.extend(_drawing_children(child))
    return targets


def _drawing_children(obj: fc.DocumentObject) -> list[fc.DocumentObject]:
    """Return the objects ``obj`` draws WITHOUT listing them in its ``Group``.

    An ``App::Link`` re-draws the solid it aliases, and that solid lives in
    ``LinkedObject`` — outside the link's own tree. It is read by NAME rather
    than through ``_linked_objects`` because a link made relative
    (``adjustRelativeLinks``, which every robot link element goes through)
    stores the reference as an ``App::PropertyXLink``, a type the generic
    property whitelist does not cover: the reference would be skipped and the
    source left on screen.

    A list-valued ``LinkedObject`` (a link to several objects) is unwrapped.
    """
    try:
        linked = getattr(obj, 'LinkedObject', None)
    except Exception:  # noqa: BLE001 - a reference that cannot be read.
        return []
    if linked is None:
        return []
    candidates = linked if isinstance(linked, (list, tuple)) else [linked]
    return [item for item in candidates if item is not None]


def _show_snapshot_objects(
    objects: list[fc.DocumentObject],
) -> dict[str, bool]:
    """Make ``objects`` visible for the capture and return the saved state.

    ``keep_visible_objects`` lists the objects the caller wants in the frame;
    an object that the user had hidden is therefore shown for the capture (its
    ``Tip`` too, otherwise a body would show nothing) and reported back as
    ``{name: False}`` so ``_restore_view_visibilities`` hides it again.

    A feature of a body is never shown — it would draw its own intermediate
    shape over the finished part; instead the ``Tip`` of the body that owns it
    is shown. The tip of every shown body-link is shown as well, because a link
    to a body with ``ShowElement`` enabled draws its linked chain through that
    tip: with the tip hidden the link draws the FIRST feature of the chain, so
    the captured part looks half built.
    """
    targets = _snapshot_draw_objects(objects)
    saved: dict[str, bool] = {}
    for target in targets:
        vobj = getattr(target, 'ViewObject', None)
        if vobj is None or bool(getattr(vobj, 'Visibility', False)):
            continue
        saved[target.Name] = False
        vobj.Visibility = True
    return saved


def _isolate_object(
    doc: fc.Document,
    target: fc.DocumentObject,
    keep_extra: Optional[set[str]] = None,
) -> dict[str, bool]:
    """Hide every object unrelated to ``target`` and return the saved state.

    The returned ``{name: visible_before}`` mapping is fed to
    ``_restore_view_visibilities`` so the document looks exactly as before the
    snapshot, whether the capture succeeded or not. The target, its subtree and
    its ancestors keep their current visibility. The ``Tip`` of every body the
    target draws through is made visible when it is hidden (a hidden tip shows
    nothing of the part) and the features of those bodies are hidden: a visible
    feature draws its own INTERMEDIATE shape, which is what makes an isolated
    capture of a linked body look half built. Both changes are reported in the
    returned mapping, so they are undone with the rest.

    ``keep_extra`` adds the names of the caller's ``keep_visible_objects`` (and
    their own subtree/ancestors, see ``_keep_visible_tree``) to the set that is
    never hidden.
    """
    saved = _show_capture_target(target)
    for body in _capture_display_bodies(target):
        tip = getattr(body, 'Tip', None)
        for feature in list(getattr(body, 'Group', []) or []):
            if getattr(feature, 'ViewObject', None) is None:
                continue
            # The Tip is what a body DRAWS: hiding it would leave the part
            # empty, which is the opposite of what the capture needs.
            if tip is not None and feature is tip:
                continue
            previous = _write_visibility(feature, False)
            if previous:
                saved[feature.Name] = previous
    keep = _keep_visible_tree(target)
    if keep_extra:
        keep |= keep_extra
    saved.update(_hide_snapshot_objects(
        doc,
        [
            obj for obj in _iter_document_objects(doc)
            if getattr(obj, 'ViewObject', None) is not None
        ],
        keep=keep,
    ))
    return saved


#: Closest and farthest gap (mm) between the element and the camera when a
#: sub-element is framed: the camera never gets closer than 3 cm to the element,
#: and a stand-off above 50 cm is clamped — the element would be a speck in a
#: frame mostly filled with empty background.
_SUBELEMENT_FOCUS_GAP_MIN_MM = 30.0
_SUBELEMENT_FOCUS_GAP_MAX_MM = 500.0

#: Gap (mm) used when the caller does not ask for one — the ROOMY view: the
#: element is framed with its surroundings instead of filling the picture.
_SUBELEMENT_FOCUS_GAP_MM = 100.0

#: Gap at which the element's own size exactly fills the frame (see
#: ``_SUBELEMENT_FRAME_OCCUPANCY``). It is the zoom reference of a capture: an
#: orthographic view cannot be zoomed by moving the camera, so the frame is
#: scaled by ``gap_mm / _SUBELEMENT_FOCUS_ZOOM_REF_MM``.
_SUBELEMENT_FOCUS_ZOOM_REF_MM = 30.0

#: Share of the frame the framed sub-element must cover. Framing the whole link
#: leaves a face/edge/vertex far too small, so the distance is derived from the
#: element's own size (see ``_frame_camera_on_subelement``).
_SUBELEMENT_FRAME_OCCUPANCY = 0.4

#: Settling times (s) between the phases of a capture: after the fit/selection,
#: after the view orientation and after the close-up camera move. The 3D view
#: applies a selection or a view change asynchronously, so a phase started too
#: early is silently dropped (the camera then keeps the previous orientation or
#: the selection highlight is missing from the image).
_SNAPSHOT_FIT_SETTLE_S = 1.0
_SNAPSHOT_VIEW_SETTLE_S = 0.5
_SNAPSHOT_ZOOM_SETTLE_S = 0.5

#: Outline width (px) of the selection highlight used for a sub-element capture,
#: and the parameters that may carry it. FreeCAD 1.1 draws the selection with
#: ``SoFCUnifiedSelection``, which has NO line-width preference of its own (a
#: ``strings`` scan of ``libFreeCADGui.so`` finds ``SelectionLineWidth`` /
#: ``HighlightLineWidth`` nowhere, only ``SelectionColor``, ``HighlightColor``
#: and the ``SelectionStyle`` enum): the selected geometry is drawn with the
#: line width of its own draw style, i.e. the view provider's ``LineWidth`` or
#: ``DefaultShapeLineWidth``. Those — and every ``SoDrawStyle`` of the rendered
#: scene graph — are what the capture changes and restores (see
#: ``_apply_highlight_line_width``).
_HIGHLIGHT_LINE_WIDTH_PX = 3
_HIGHLIGHT_WIDTH_PARAMETERS: tuple[str, ...] = ('DefaultShapeLineWidth',)


def _robot_link_dynamic_object(
    doc: fc.Document,
    obj: fc.DocumentObject,
) -> fc.DocumentObject:
    """Return the dynamic link that draws ``obj`` inside a robot link.

    A robot link holds one ``App::Link`` per element, named ``real_...``, and
    THAT link carries the link's own placement — the source body does not (it is
    hidden and may be linked by several robot links, e.g. four wheels built from
    one ``wheel`` body). Capturing "only the robot link" therefore means
    capturing the ``real_...`` link, not the shared source object.

    This is the STRICT addressing rule of ``only_robot_link=true``, so ``obj``
    must be the robot link (``l_...``) or its Real element link
    (``real_l_...``). Everything else is refused with an error that names the
    link to use instead:

    - an object INSIDE the Real tree (the wrapper, a body, a feature) —
      ``_find_link_by_real_tree`` would return an arbitrary link among those
      filled from the same source body;
    - a source body — ambiguous (several links) or not linked at all.
    """
    if is_link(obj):
        return _find_link_real_element(obj)
    # STRICT: the only accepted non-link target is the Real element link itself
    # (``real_l_...``). An object INSIDE the Real tree (the wrapper, a body, a
    # feature) is shared by every link filled from the same source body, and
    # ``_find_link_by_real_tree`` would hand back an ARBITRARY one of them - the
    # very ambiguity a strict reference exists to remove.
    for candidate in doc.Objects:
        if not is_link(candidate):
            continue
        try:
            real = _find_link_real_element(candidate)
        except RuntimeError:
            continue
        if real is obj or real.Name == obj.Name:
            return real
    _link_obj, real_link = _find_link_by_real_tree(doc, obj.Name)
    if real_link is not None:
        raise RuntimeError(
            f'"{obj.Name}" is an object INSIDE the Real element of robot link '
            f'"{_link_obj.Name}", not the link itself. only_robot_link=true '
            'needs the link, so the reference says WHICH link it means: pass '
            f'"{_link_obj.Name}" or "{real_link.Name}". An object inside the '
            'tree is shared by every link filled from the same source body, so '
            'naming it would capture an arbitrary one of them. Pass '
            'only_robot_link=false to capture the object in its own right.',
        )
    holders: list[fc.DocumentObject] = []
    for candidate in doc.Objects:
        if not is_link(candidate):
            continue
        reals = list(getattr(candidate, 'Real', []) or [])
        if any(
            item is obj or getattr(item, 'Name', '') == obj.Name for item in reals
        ):
            holders.append(candidate)
    if len(holders) == 1:
        return _find_link_real_element(holders[0])
    if len(holders) > 1:
        names = ', '.join(holder.Name for holder in holders)
        raise RuntimeError(
            f'"{obj.Name}" is the source of several robot links: {names}. '
            'Pass the robot link (or its subelement path) instead, so the '
            'dynamic link and its own placement are unambiguous.',
        )
    raise RuntimeError(
        f'"{obj.Name}" is not linked by any robot link, so there is no dynamic '
        'link to capture. Use only_robot_link=False to capture the object '
        'itself.',
    )


def _subelement_focus_object(
    doc: fc.Document,
    subelement: str,
    only_robot_link: bool = False,
) -> tuple[fc.DocumentObject, Any, dict[str, Any]]:
    """Resolve a sub-element path to ``(focus_object, point, geometry)``.

    ``subelement`` is the same path the measuring and positioning tools take
    (``<real_link>.<inner_link_name>.<feature>.<subelement>``) or an LCS name.
    The returned object is what gets isolated and framed — the robot link that
    owns the geometry, or its dynamic ``real_...`` link when
    ``only_robot_link`` is set (see ``_robot_link_dynamic_object``) — and the
    point is the element's representative point in GLOBAL coordinates (a
    face/edge centre-of-mass, a vertex point, an LCS origin): the point the
    camera must look at.

    ``geometry`` is the ``_measure_reference`` dictionary; its ``shape`` is the
    element in global coordinates, whose size drives the camera distance so the
    element fills about 40 % of the frame.
    """
    geom = _measure_reference(doc, subelement, only_robot_link)
    point = _measure_point(geom)
    if point is None:
        raise RuntimeError(
            f'Cannot read the position of the sub-element "{subelement}".',
        )
    focus: Optional[fc.DocumentObject] = None
    owner = doc.getObject(geom['object'])
    if not only_robot_link:
        # The caller named the object itself: frame THAT object, no matter
        # whether a robot link happens to be linked from it.
        focus = owner
    elif owner is not None and is_link(owner):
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
    if only_robot_link:
        focus = _robot_link_dynamic_object(doc, focus)
    return focus, point, geom


def _subelement_half_extents(
    sub_shape: Any,
    center: Any,
    right: Any,
    up: Any,
) -> tuple[float, float]:
    """Return the element's half extents on the image plane.

    The bounding-box corners are projected onto the camera's right and up axes,
    so a flat face is measured by its real outline instead of by its box
    diagonal — the diagonal would make the element look smaller than requested
    in a slightly oblique view.
    """
    box = getattr(sub_shape, 'BoundBox', None)
    if box is None:
        return 0.0, 0.0
    half_width = 0.0
    half_height = 0.0
    for x in (box.XMin, box.XMax):
        for y in (box.YMin, box.YMax):
            for z in (box.ZMin, box.ZMax):
                offset = fc.Vector(x - center.x, y - center.y, z - center.z)
                half_width = max(half_width, abs(offset.dot(right)))
                half_height = max(half_height, abs(offset.dot(up)))
    return half_width, half_height


def _camera_aspect(camera: Any, default: float = 4.0 / 3.0) -> float:
    """Return the camera's horizontal/vertical aspect ratio."""
    try:
        aspect = float(camera.aspectRatio.getValue())
        if aspect > 0.0:
            return aspect
    except Exception:  # noqa: BLE001
        pass
    return default


def _frame_camera_on_subelement(
    view3d: Any,
    point: Any,
    sub_shape: Any = None,
    gap_mm: float = _SUBELEMENT_FOCUS_GAP_MM,
    occupancy: float = _SUBELEMENT_FRAME_OCCUPANCY,
) -> bool:
    """Aim the camera at a sub-element and size the frame to it.

    Fitting the view to a link frames the WHOLE link, so a face, edge or vertex
    would be a speck in the image. The distance is therefore derived from the
    element's own size: the element must fit in the frame completely and cover
    about ``occupancy`` (40 %) of it.

    - perspective camera: ``d = half_extent / (occupancy * tan(fov / 2))`` from
      the vertical field of view, and the horizontal extent is checked against
      the aspect ratio;
    - orthographic camera: its ``height`` (the world height of the view volume)
      is scaled instead, because sliding an orthographic camera changes nothing.

    ``gap_mm`` and the element's own radius are a lower bound on the distance, so
    the camera never lands inside the element's bounding box. An orthographic
    camera is not moved by that bound at all — its picture is sized by
    ``height`` alone — so the same gap gave the same picture for every value
    (``gap_mm: 100`` came out identical to ``30``). The gap is therefore applied
    to it as the zoom it produces for a perspective camera, relative to
    ``_SUBELEMENT_FOCUS_ZOOM_REF_MM``: at that gap the element-sized framing is
    used unchanged and a larger gap widens the frame proportionally. The default
    gap is the roomy one (``_SUBELEMENT_FOCUS_GAP_MM``), so a plain sub-element
    capture shows the feature with room around it and ``gap_mm: 30`` tightens it
    to fill the frame. The view direction set by ``viewXxx()`` is kept — the
    camera only slides along it and re-aims at the element — which is why the
    front/side/isometric argument still works.

    Returns ``True`` when the camera was changed.
    """
    try:
        from pivy import coin
    except ImportError:  # pragma: no cover - pivy ships with FreeCAD.
        return False
    camera = view3d.getCameraNode()
    if camera is None:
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

    center = point
    half_width = 0.0
    half_height = 0.0
    radius = 0.0
    box = getattr(sub_shape, 'BoundBox', None)
    if box is not None:
        center = fc.Vector(box.Center)
        try:
            rotation = view3d.getCameraOrientation()
            right = rotation.multVec(fc.Vector(1.0, 0.0, 0.0))
            up = rotation.multVec(fc.Vector(0.0, 1.0, 0.0))
        except Exception:  # noqa: BLE001
            right = fc.Vector(1.0, 0.0, 0.0)
            up = fc.Vector(0.0, 0.0, 1.0)
        half_width, half_height = _subelement_half_extents(
            sub_shape, center, right, up,
        )
        size = box.DiagonalLength
        radius = 0.5 * size if size > 0.0 else 0.0

    occupancy = min(0.95, max(0.05, float(occupancy)))
    # Lower bound: stay outside the element's own box with the requested gap.
    distance = max(float(gap_mm), radius + float(gap_mm) if radius > 0.0 else 0.0)
    is_orthographic = 'Orthographic' in type(camera).__name__
    if is_orthographic:
        aspect = _camera_aspect(camera)
        needed = 0.0
        if half_height > 0.0:
            needed = max(needed, 2.0 * half_height / occupancy)
        if half_width > 0.0 and aspect > 0.0:
            needed = max(needed, 2.0 * half_width / (occupancy * aspect))
        if needed > 0.0:
            # The stand-off below only moves the camera, and an orthographic
            # camera renders the same picture from any distance: its ``height``
            # IS the frame. So the gap is turned into the zoom it would produce
            # for a perspective camera. At ``_SUBELEMENT_FOCUS_ZOOM_REF_MM`` the
            # framing is exactly the element-sized one above; a larger gap widens
            # the frame and the element shrinks in it.
            zoom = max(float(gap_mm), 0.0) / _SUBELEMENT_FOCUS_ZOOM_REF_MM
            needed *= max(1.0, zoom)
            try:
                camera.height.setValue(needed)
            except Exception:  # noqa: BLE001
                pass
            distance = max(distance, needed)
    else:
        fov = float(getattr(camera, 'height', 0.0) or 0.0)
        if fov <= 0.0:
            fov = math.radians(45.0)
        tan_half = math.tan(min(1.5, max(0.05, fov)) / 2.0)
        aspect = _camera_aspect(camera)
        needed = 0.0
        if half_height > 0.0:
            needed = max(needed, half_height / (occupancy * tan_half))
        if half_width > 0.0 and aspect > 0.0:
            needed = max(needed, half_width / (occupancy * tan_half * aspect))
        if needed > 0.0:
            distance = max(distance, needed)

    position = fc.Vector(
        center.x + direction.x * distance,
        center.y + direction.y * distance,
        center.z + direction.z * distance,
    )
    try:
        camera.position.setValue(position.x, position.y, position.z)
        camera.pointAt(coin.SbVec3f(center.x, center.y, center.z))
    except Exception:  # noqa: BLE001 - a camera node without those methods.
        return False
    focal = getattr(camera, 'focalDistance', None)
    if focal is not None:
        try:
            focal.setValue(max(distance, 1.0))
        except Exception:  # noqa: BLE001
            pass
    return True


def _iter_draw_styles(node: Any) -> Iterator[Any]:
    """Yield the ``SoDrawStyle`` nodes of a coin scene graph."""
    try:
        from pivy import coin
    except ImportError:  # pragma: no cover - pivy ships with FreeCAD.
        return
    stack = [node]
    seen: set[int] = set()
    while stack:
        current = stack.pop()
        if current is None or id(current) in seen:
            continue
        seen.add(id(current))
        if isinstance(current, coin.SoDrawStyle):
            yield current
        try:
            stack.extend(list(current.getChildren() or []))
        except Exception:  # noqa: BLE001
            continue


def _apply_highlight_line_width(
    objects: list[fc.DocumentObject],
) -> list[tuple[Any, ...]]:
    """Make the selection outline of ``objects`` 3 px wide.

    Returns undo records for ``_restore_highlight_line_width``.

    ``SelectionStyle`` in FreeCAD 1.1 has no line-width of its own, so the width
    of the selected geometry comes from the object's own draw style. Every
    mechanism that can carry it is written, each one guarded and skipped when
    unavailable:

    - the ``View/DefaultShapeLineWidth`` user parameter, but ONLY when it
      already exists (writing a missing key would add it to ``user.cfg`` for
      good) — it is the fallback of every view provider without its own width;
    - the ``LineWidth`` view property of a ``ViewProviderPartExt``;
    - every ``SoDrawStyle`` of the object's coin scene graph, which is what the
      renderer really uses for the outline.
    """
    records: list[tuple[Any, ...]] = []
    try:
        params = fc.ParamGet('User parameter:BaseApp/Preferences/View')
    except Exception:  # noqa: BLE001
        params = None
    if params is not None:
        for name in _HIGHLIGHT_WIDTH_PARAMETERS:
            try:
                old = params.GetFloat(name, 0.0)
            except Exception:  # noqa: BLE001
                continue
            if old <= 0.0:
                continue
            try:
                params.SetFloat(name, float(_HIGHLIGHT_LINE_WIDTH_PX))
            except Exception:  # noqa: BLE001
                continue
            records.append(('param', params, name, old))
    for obj in objects:
        vobj = getattr(obj, 'ViewObject', None)
        if vobj is None:
            continue
        if hasattr(vobj, 'LineWidth'):
            try:
                old_width = float(vobj.LineWidth)
                vobj.LineWidth = float(_HIGHLIGHT_LINE_WIDTH_PX)
                records.append(('vobj', vobj, old_width))
            except Exception:  # noqa: BLE001
                pass
        for style in _iter_draw_styles(getattr(vobj, 'RootNode', None)):
            try:
                style_width = float(style.lineWidth.getValue())
            except Exception:  # noqa: BLE001
                continue
            if style_width <= 0.0:
                continue
            try:
                style.lineWidth.setValue(float(_HIGHLIGHT_LINE_WIDTH_PX))
            except Exception:  # noqa: BLE001
                continue
            records.append(('style', style, style_width))
    return records


#: Colour of the sub-element overlay drawn for a snapshot (bright green).
_HIGHLIGHT_OVERLAY_RGB: tuple[float, float, float] = (0.1, 0.95, 0.1)

#: Name every temporary highlight node is tagged with. ``removeChild`` matches by
#: node identity, and a redraw during the capture can replace or re-parent the
#: graph the node was added to - the node then survived the ``finally`` block and
#: the object kept its green edges and vertex dots AFTER the snapshot. The tag
#: lets the cleanup find and remove the node wherever it ended up.
_HIGHLIGHT_OVERLAY_NAME = 'RobotCADHighlightOverlay'

#: The overlay nodes that a capture added to a viewer graph, in the order they
#: were added. ``get_snapshot`` clears this list when it purges (see
#: ``_purge_highlight_overlays``), and ``_remove_highlight_overlay`` drops the
#: entry of the node it removed. A node that a redraw re-parented cannot be found
#: by ``removeChild`` on the remembered graph any more, so the registry is what
#: lets the NEXT capture detach it from whichever graph it ended up in - without
#: it the green faces, edges and vertex dots of a highlight stayed in every
#: later picture until the project was reloaded.
_ACTIVE_HIGHLIGHT_NODES: list[Any] = []

#: Colour of the copy that STANDS IN for a highlighted WHOLE object. Deep,
#: strongly saturated green: the copy REPLACES the object in the picture and is
#: translucent, so a pale tint reads as grey/blue and the highlight is lost.
_HIGHLIGHT_SOLID_RGB: tuple[float, float, float] = (0.1, 0.9, 0.1)


def _add_highlight_overlay(
    view3d: Any,
    shape: Any,
    rgb: Optional[tuple[float, float, float]] = None,
    transparency: float = 0.25,
    edges: bool = True,
    vertices: bool = False,
    line_width: float = 0.0,
) -> Optional[tuple[Any, Any]]:
    """Draw ``shape`` into the 3D view as a bright, semi-transparent overlay.

    ``get_snapshot`` selects the element, but FreeCAD draws a selection with the
    theme's selection options and that overlay is NOT reliably part of the
    offscreen render ``saveImage()`` produces: the element is highlighted in the
    GUI and gone from the image. The overlay is built from the ELEMENT's own
    geometry (its own tessellation and boundary edges), added to the view's scene
    graph for the capture and removed again afterwards, so the mark is in the
    pixels however FreeCAD renders the selection.

    The node is wrapped in an ``SoAnnotation``, which is coin's own "draw on
    top" node: its content is drawn with the depth test forced to ALWAYS and it
    is appended LAST to the scene graph, so it is rasterised over every other
    object. This is what makes a highlighted object visible THROUGH the parts
    standing in front of it, exactly like a hovered object in the tree - a
    colour change alone does not help there, the neighbours simply cover it.

    ``edges`` and ``vertices`` are built INSIDE the same on-top annotation, so a
    highlighted object shows its edges and its vertex dots THROUGH the
    neighbours too - transparent faces alone would let the part show through but
    leave its outline hidden behind the parts in front.

    ``shape`` must already be in GLOBAL coordinates (that is what
    ``_measure_reference`` and ``_placed_shape_and_ranges`` return). Returns
    ``(scene_graph, node)`` for ``_remove_highlight_overlay``, or ``None`` when
    it cannot be built.
    """
    try:
        from pivy import coin
    except ImportError:  # pragma: no cover - pivy ships with FreeCAD.
        return None
    if shape is None:
        return None
    scene_graph = None
    try:
        scene_graph = view3d.getSceneGraph()
    except Exception:  # noqa: BLE001 - API may differ.
        scene_graph = None
    if scene_graph is None:
        # Older views expose the graph through the viewer only.
        try:
            scene_graph = view3d.getViewer().getSceneGraph()
        except Exception:  # noqa: BLE001
            return None
    if scene_graph is None:
        return None
    # ``SoAnnotation`` forces the depth test to ALWAYS for its content, so the
    # overlay is not rejected behind a nearer part. Older coin without it gets
    # a plain separator with an explicit depth-test-free buffer.
    try:
        node = coin.SoAnnotation()
    except Exception:  # noqa: BLE001
        node = coin.SoSeparator()
        try:
            depth = coin.SoDepthBuffer()
            depth.test.setValue(False)
            depth.write.setValue(False)
            node.addChild(depth)
        except Exception:  # noqa: BLE001
            pass
    # The overlay is coincident with the part's own face, so a polygon offset
    # pulls it towards the camera and it is drawn ON the part instead of
    # fighting with it in the depth buffer. Optional: an older coin has no
    # ``SoPolygonOffset`` and the overlay then works without it.
    try:
        polygon_offset = coin.SoPolygonOffset()
        polygon_offset.factor.setValue(-1.0)
        polygon_offset.units.setValue(-1.0)
        polygon_offset.styles.setValue(coin.SoPolygonOffset.FILLED)
        node.addChild(polygon_offset)
    except Exception:  # noqa: BLE001 - optional node.
        pass
    highlight_rgb = rgb if rgb is not None else _HIGHLIGHT_OVERLAY_RGB
    try:
        color = coin.SoBaseColor()
        color.rgb.setValue(*highlight_rgb)
        material = coin.SoMaterial()
        material.diffuseColor.setValue(*highlight_rgb)
        material.emissiveColor.setValue(*highlight_rgb)
        # The AMBIENT colour is what makes the overlay read as one flat green
        # tint instead of a shaded copy of the part: the lights of the scene
        # scale the diffuse term, so a light-grey/blue part standing behind the
        # overlay kept dominating the pixels. Ambient is not lit and no
        # specular highlight is added, so the tint is uniform.
        material.ambientColor.setValue(*highlight_rgb)
        material.specularColor.setValue(0.0, 0.0, 0.0)
        material.shininess.setValue(0.0)
        # The emissive colour is what survives the offscreen render: a diffuse
        # only overlay is washed out by the part's own shading.
        material.transparency.setValue(float(transparency))
        hints = coin.SoShapeHints()
        hints.vertexOrdering = coin.SoShapeHints.COUNTERCLOCKWISE
        hints.shapeType = coin.SoShapeHints.SOLID
        node.addChild(color)
        node.addChild(material)
        node.addChild(hints)
        points, triangles = shape.tessellate(0.2)
        if points and triangles:
            coordinates = coin.SoCoordinate3()
            coordinates.point.setValues(
                [(point.x, point.y, point.z) for point in points],
            )
            faces = coin.SoIndexedFaceSet()
            faces.coordIndex.setValues(
                [
                    index
                    for triangle in triangles
                    for index in (*triangle, -1)
                ],
            )
            node.addChild(coordinates)
            node.addChild(faces)
        # The boundary is drawn as a thick OPAQUE line, so a flat face is still
        # identified when the camera looks at it edge-on. A WHOLE-OBJECT overlay
        # switches this off: hundreds of opaque edges drawn over the scene would
        # turn the picture into a wireframe.
        line_points: list[tuple[float, float, float]] = []
        line_index: list[int] = []
        for edge in (list(getattr(shape, 'Edges', []) or []) if edges else []):
            try:
                discretized = list(edge.discretize(30))
            except Exception:  # noqa: BLE001
                continue
            start = len(line_points)
            line_points.extend(
                (point.x, point.y, point.z) for point in discretized
            )
            line_index.extend(range(start, len(line_points)))
            line_index.append(-1)
        if line_points:
            line_material = coin.SoMaterial()
            line_material.diffuseColor.setValue(*highlight_rgb)
            line_material.emissiveColor.setValue(*highlight_rgb)
            # The outline must stay readable over the object's own saturated
            # faces, so it is unlit as well and fully opaque.
            line_material.ambientColor.setValue(*highlight_rgb)
            line_material.specularColor.setValue(0.0, 0.0, 0.0)
            line_material.shininess.setValue(0.0)
            line_material.transparency.setValue(0.0)
            draw_style = coin.SoDrawStyle()
            # ``line_width`` lets a WHOLE-OBJECT overlay ask for thin lines: a
            # part with hundreds of edges drawn 5 px wide over the scene would
            # hide the rest of the picture.
            draw_style.lineWidth.setValue(
                float(line_width)
                if line_width > 0.0
                else float(_HIGHLIGHT_LINE_WIDTH_PX) + 2.0,
            )
            line_coordinates = coin.SoCoordinate3()
            line_coordinates.point.setValues(line_points)
            line_set = coin.SoIndexedLineSet()
            line_set.coordIndex.setValues(line_index)
            node.addChild(line_material)
            node.addChild(draw_style)
            node.addChild(line_coordinates)
            node.addChild(line_set)
        # The VERTICES are drawn as dots in the same depth-test-free annotation,
        # so they are visible through a part standing in front as well.
        vertex_points: list[tuple[float, float, float]] = []
        if vertices:
            for vertex in list(getattr(shape, 'Vertexes', []) or []):
                try:
                    point = vertex.Point
                except Exception:  # noqa: BLE001
                    continue
                vertex_points.append((point.x, point.y, point.z))
        if vertex_points:
            vertex_material = coin.SoMaterial()
            vertex_material.diffuseColor.setValue(*highlight_rgb)
            vertex_material.emissiveColor.setValue(*highlight_rgb)
            vertex_material.ambientColor.setValue(*highlight_rgb)
            vertex_material.specularColor.setValue(0.0, 0.0, 0.0)
            vertex_material.shininess.setValue(0.0)
            vertex_material.transparency.setValue(0.0)
            vertex_style = coin.SoDrawStyle()
            # The vertex dot is kept SMALL (half of what the edge itself uses):
            # a dot any bigger merges into a blob on a dense part, and the
            # hovered look marks a vertex with a modest point, not a disc.
            vertex_style.pointSize.setValue(
                (float(_HIGHLIGHT_LINE_WIDTH_PX) + 3.0) / 2.0,
            )
            vertex_coordinates = coin.SoCoordinate3()
            vertex_coordinates.point.setValues(vertex_points)
            point_set = coin.SoPointSet()
            node.addChild(vertex_material)
            node.addChild(vertex_style)
            node.addChild(vertex_coordinates)
            node.addChild(point_set)
        # The node is TAGGED, so the cleanup can find it again even when a
        # redraw has re-parented it: a plain ``removeChild`` matches by node
        # identity, and a node that the viewer moved or wrapped again would then
        # survive the capture and stay drawn over the scene for good (the
        # highlight that "stayed green" after a snapshot).
        try:
            node.setName(_HIGHLIGHT_OVERLAY_NAME)
        except Exception:  # noqa: BLE001 - older coin: the sweep still runs.
            pass
        scene_graph.addChild(node)
        # Remembered BEFORE the capture: the cleanup looks the node up here when
        # ``removeChild`` on ``scene_graph`` no longer finds it.
        _ACTIVE_HIGHLIGHT_NODES.append(node)
    except Exception:  # noqa: BLE001 - the highlight must never break a capture.
        return None
    return scene_graph, node


def _add_highlight_solid_overlay(
    view3d: Any,
    obj: fc.DocumentObject,
    rgb: Optional[tuple[float, float, float]] = None,
) -> Optional[tuple[Any, Any]]:
    """Build the green ghost that STANDS IN for ``obj`` during a capture.

    The parts standing in front of the object are simply drawn later and cover
    it, so a colour change alone cannot make it visible. This builds a
    translucent copy of the object's geometry in GLOBAL coordinates, wraps it in
    ``SoAnnotation`` (depth test forced to ALWAYS) and appends it as the LAST
    child of the view's scene graph, so the copy is rasterised over everything
    else and the object stays visible THROUGH its neighbours, exactly like a
    hovered object in the tree.

    The copy has to be the ONLY drawing of the object, otherwise the picture
    reads as a green film laid over an unchanged part: the copy is translucent,
    so it lets the object's own opaque grey faces show through it. The object's
    own drawing is therefore switched off for the capture by
    ``_hide_highlight_source``, and what the picture shows IS the object - green
    and see-through.

    The copy carries the object's EDGES and VERTICES too, built inside the same
    annotation: a translucent face lets the neighbours show through, but the
    outline and the vertex dots would stay hidden behind them, and without an
    outline a large many-faced part becomes an unreadable green blob. The lines
    are kept thin so the part does not turn into a wireframe.

    Removed again by ``_remove_highlight_overlay`` after the capture.
    """
    shape_obj = _resolve_shape_object(obj)
    if shape_obj is None:
        return None
    try:
        shape = shape_obj.Shape
        ancestor = _ancestor_placement(shape_obj)
        global_shape = shape.copy()
        if not ancestor.isIdentity():
            global_shape.transformShape(ancestor.Matrix)
    except Exception:  # noqa: BLE001 - no geometry, no overlay.
        return None
    if _is_null_shape(global_shape):
        return None
    return _add_highlight_overlay(
        view3d,
        global_shape,
        # A SATURATED green: the copy replaces the object in the picture, so a
        # pale tint would be lost against a light scene. The highlight is
        # requested in green and has to stay recognisable over any background.
        rgb=(rgb if rgb is not None else _HIGHLIGHT_SOLID_RGB),
        # Half transparent: this copy is the ONLY drawing of the object during
        # the capture, so this value alone decides how much of the scene behind
        # it shows through. 50 % keeps the green recognisable while still
        # reading as a ghost instead of a painted-over part.
        transparency=0.5,
        # Edges and vertices belong to the highlight: they must be visible
        # THROUGH the overlapping parts as well, so they are drawn inside the
        # same annotation.
        edges=True,
        vertices=True,
        line_width=2.0,
    )


def _hide_highlight_source(obj: fc.DocumentObject) -> dict[str, bool]:
    """Hide the object's OWN drawing while the green ghost stands in for it.

    The ghost copy built by ``_add_highlight_solid_overlay`` is translucent, so
    it cannot hide anything by itself: the object's own opaque grey faces stayed
    visible through it and the picture read as a green film laid over an
    unchanged part instead of a green, see-through object. Switching the object's
    own drawing OFF makes the copy the only drawing of it, which is what turns
    the target ITSELF into the ghost.

    Nothing of the document is written: ``Visibility`` is a view flag, not an
    appearance property - no colour, no transparency and no per-face material is
    touched, so an imported STEP part (one colour per face) cannot be left
    tinted. The returned ``{name: visible_before}`` mapping is fed to
    ``_restore_view_visibilities`` in the ``finally`` block of ``get_snapshot``,
    so the document looks exactly as before the capture.

    Both the object and the object whose ``Shape`` the copy was built from are
    hidden, because for a ``Cross::Link`` those differ: the geometry is drawn by
    the ``real_...`` ``App::Link`` and not by the link container.

    The SUBTREE of those objects is hidden as well. A container (``App::Part``,
    an ``App::Link`` to one) has no geometry of its own: its ``Shape`` is
    aggregated from its children, and the children are what actually draws it.
    Hiding only the container left the children painted in their normal grey
    over the translucent ghost - the duplicated drawing that made the picture
    look like an untouched part again. The copy is built from the AGGREGATED
    shape, so it already stands in for every child.

    An object without a view representation (headless FreeCAD) contributes
    nothing to the returned mapping.
    """
    shape_obj = _resolve_shape_object(obj)
    roots: list[fc.DocumentObject] = []
    if shape_obj is not None:
        roots.append(shape_obj)
    if not any(root is obj for root in roots):
        roots.append(obj)
    targets: list[fc.DocumentObject] = []
    seen: set[int] = set()
    stack = list(roots)
    while stack:
        candidate = stack.pop()
        if id(candidate) in seen:
            continue
        seen.add(id(candidate))
        targets.append(candidate)
        stack.extend(list(getattr(candidate, 'Group', []) or []))
    hidden: dict[str, bool] = {}
    for candidate in targets:
        vobj = getattr(candidate, 'ViewObject', None)
        if vobj is None:
            continue
        try:
            if not bool(vobj.Visibility):
                continue
        except Exception:  # noqa: BLE001 - a view provider without the flag.
            continue
        hidden[candidate.Name] = True
        try:
            vobj.Visibility = False
        except Exception:  # noqa: BLE001 - read-only or unsupported.
            hidden.pop(candidate.Name, None)
    return hidden


def _detach_highlight_node(node: Any) -> bool:
    """Detach ``node`` from whatever graph it currently hangs in (best effort).

    The node cannot be removed through the graph it was ADDED to: a redraw
    during the capture rebuilds the viewer's graph, and the node is then a child
    of a different group, so ``removeChild`` on the remembered root silently did
    nothing and the overlay stayed drawn over the scene for good - the highlight
    that "stayed green" after the snapshot.

    Every view graph is therefore WALKED and the node is removed from the group
    that really holds it. The match goes through ``SoGroup.findChild``: pivy
    hands out a new Python wrapper for the same coin node on every access, so
    ``child is node`` never matches and an identity comparison would silently
    miss the node.
    """
    if node is None:
        return False
    detached = False
    for root in _snapshot_view_roots():
        stack = [root]
        visited: set[int] = set()
        while stack:
            current = stack.pop()
            if current is None or id(current) in visited:
                continue
            visited.add(id(current))
            try:
                children = list(current.getChildren() or [])
            except Exception:  # noqa: BLE001 - not a group, skip its subtree.
                continue
            for child in children:
                # Only a DIRECT child can be removed through ``current``, and
                # only the node itself is matched (``findChild`` would also
                # report a match deep below and then delete the wrong level of
                # the graph).
                try:
                    same = int(current.findChild(child)) >= 0
                except Exception:  # noqa: BLE001
                    same = False
                if not same:
                    continue
                if child is node:
                    try:
                        current.removeChild(child)
                        detached = True
                        continue
                    except Exception:  # noqa: BLE001
                        pass
                stack.append(child)
    return detached


def _snapshot_view_roots() -> list[Any]:
    """Return every coin scene graph that can hold a highlight node.

    The graph a node was added to is NOT necessarily the graph of the ACTIVE
    view: a document can own several 3D views, the active document can change
    between two captures, and a redraw can swap the graph behind the same view.
    The views of every open GUI document are therefore collected, and the
    viewer's own graph is added for each of them (the two are different objects:
    ``View3DInventorPy.getSceneGraph`` returns the document's graph, while the
    viewer holds the graph that is really rendered).
    """
    roots: list[Any] = []
    documents: list[Any] = []
    try:
        opened = fcgui.listDocuments()
        # The API returns a ``{name: view}`` mapping, but a list is accepted too
        # so a different FreeCAD build cannot silently reduce this to the active
        # document (and let a node in another view survive).
        if hasattr(opened, 'values'):
            documents.extend(list(opened.values()))
        else:
            documents.extend(list(opened or []))
    except Exception:  # noqa: BLE001 - older API, or no GUI at all.
        documents = []
    try:
        active = fcgui.ActiveDocument
    except Exception:  # noqa: BLE001 - no GUI document.
        active = None
    if active is not None:
        documents.append(active)
    seen_docs: set[int] = set()
    for gui_doc in documents:
        if gui_doc is None or id(gui_doc) in seen_docs:
            continue
        seen_docs.add(id(gui_doc))
        views: list[Any] = []
        try:
            views.extend(list(gui_doc.getActiveView() or []))
        except Exception:  # noqa: BLE001 - not a list in some versions.
            pass
        try:
            active_view = gui_doc.ActiveView
        except Exception:  # noqa: BLE001 - document without a view.
            active_view = None
        if active_view is not None:
            views.append(active_view)
        for view in views:
            if view is None:
                continue
            for getter in ('getSceneGraph', 'graph'):
                try:
                    graph = getattr(view, getter)
                    graph = graph() if callable(graph) else graph
                except Exception:  # noqa: BLE001
                    continue
                if graph is not None:
                    roots.append(graph)
            try:
                roots.append(view.getViewer().getSceneGraph())
            except Exception:  # noqa: BLE001 - canvas without a viewer.
                pass
    return roots


def _remove_highlight_overlay(overlay: Optional[tuple[Any, Any]]) -> None:
    """Remove the overlay node built by ``_add_highlight_overlay``.

    The node is removed BY IDENTITY FIRST and then BY TAG, and it is looked up
    through the registry of every node this module added, not only through the
    graph that was remembered at build time: a redraw during the capture can
    re-parent or replace that graph, and a removal that only knew the old root
    left the overlay drawn (the green edges and vertex dots that survived a
    snapshot).
    """
    scene_graph = None
    node = None
    if overlay:
        scene_graph, node = overlay
    if node is not None:
        if scene_graph is not None:
            try:
                scene_graph.removeChild(node)
            except Exception:  # noqa: BLE001
                pass
        _detach_highlight_node(node)
        try:
            _ACTIVE_HIGHLIGHT_NODES.remove(node)
        except ValueError:
            pass
    # The tag sweep is the safety net for an overlay whose tuple was lost (a
    # capture that failed before it could return one): the viewer graphs are
    # walked and every tagged node is dropped, wherever it is nested.
    _purge_highlight_overlays()


def _sweep_highlight_overlays(scene_graph: Any) -> int:
    """Remove every tagged highlight node from ``scene_graph`` (best effort).

    The walk is RECURSIVE: the tag may end up nested when the viewer wraps the
    added node into its own group, and a sweep that only looked at the direct
    children would miss it and leave the highlight on screen.

    A node is removed from the group it was FOUND in (``current``), not from the
    node the walk started at: a nested overlay belongs to its own parent, and
    removing it from the root did nothing. Returns how many nodes were dropped.
    """
    if scene_graph is None:
        return 0
    removed = 0
    stack = [scene_graph]
    seen: set[int] = set()
    while stack:
        current = stack.pop()
        if current is None or id(current) in seen:
            continue
        seen.add(id(current))
        try:
            children = list(current.getChildren() or [])
        except Exception:  # noqa: BLE001
            continue
        for child in children:
            try:
                tagged = str(child.getName()) == _HIGHLIGHT_OVERLAY_NAME
            except Exception:  # noqa: BLE001
                tagged = False
            if tagged:
                try:
                    current.removeChild(child)
                    removed += 1
                except Exception:  # noqa: BLE001
                    pass
                continue
            stack.append(child)
    return removed


def _purge_highlight_overlays() -> int:
    """Remove EVERY highlight overlay this module ever added (best effort).

    Two independent sources are used, so nothing can hide:

    - the nodes remembered in ``_ACTIVE_HIGHLIGHT_NODES`` are detached from
      whichever root now owns them;
    - every view's scene graph is swept for nodes carrying the tag.

    Called at the END of every capture (cleanup) and at the START of the next
    one: a node that somehow survived is then removed BEFORE the new picture is
    taken, so a leftover from an earlier capture can never show up again, which
    is what made the highlight look permanent.
    """
    removed = 0
    for node in list(_ACTIVE_HIGHLIGHT_NODES):
        if _detach_highlight_node(node):
            removed += 1
    roots = _snapshot_view_roots()
    for root in roots:
        removed += _sweep_highlight_overlays(root)
    _ACTIVE_HIGHLIGHT_NODES.clear()
    return removed


def _restore_highlight_line_width(records: list[tuple[Any, ...]]) -> None:
    """Undo ``_apply_highlight_line_width`` (best effort, newest first)."""
    for record in reversed(records):
        kind = record[0]
        try:
            if kind == 'param':
                _kind, params, name, old = record
                params.SetFloat(name, old)
            elif kind == 'vobj':
                _kind, vobj, old = record
                vobj.LineWidth = old
            elif kind == 'style':
                _kind, style, old = record
                style.lineWidth.setValue(old)
        except Exception:  # noqa: BLE001
            continue


def _selected_entries(doc: fc.Document) -> list[tuple[str, list[str]]]:
    """Return the current selection as ``(object_name, subelement_paths)``."""
    saved: list[tuple[str, list[str]]] = []
    try:
        entries = fcgui.Selection.getSelectionEx(doc.Name, 0)
    except Exception:  # noqa: BLE001
        return saved
    for entry in entries or []:
        name = str(getattr(entry, 'ObjectName', '') or '')
        if not name:
            continue
        sub_names = [
            str(item) for item in list(getattr(entry, 'SubElementNames', []) or [])
        ]
        saved.append((name, sub_names))
    return saved


def _restore_selection(
    doc: fc.Document,
    saved: list[tuple[str, list[str]]],
    captured: str = '',
) -> None:
    """Put the selection back the way it was before the snapshot.

    The PRESELECTION is cleared as well: FreeCAD draws a preselected element in
    the theme's preselection colour (GREEN by default) on its faces, edges AND
    vertex dots, and a preselection left behind by the capture looked exactly
    like a highlight that was never removed - the part kept its green edges and
    vertices in the 3D view until the project was reloaded.

    ``captured`` is the object the capture had to select for its camera fit; it
    is DROPPED from the restored set. Restoring it would re-apply the very
    selection the snapshot made, and since the user's selection is saved at the
    START of every capture, one leftover selection then fed itself into every
    later snapshot: the object stayed drawn in the selection colour (green
    edges, green vertex dots) for good.
    """
    try:
        fcgui.Selection.clearPreselection()
    except Exception:  # noqa: BLE001 - older API: the selection clear follows.
        pass
    try:
        fcgui.Selection.clearSelection(doc.Name)
    except Exception:  # noqa: BLE001
        try:
            fcgui.Selection.clearSelection()
        except Exception:  # noqa: BLE001
            return
    for name, sub_names in saved:
        if captured and name == captured:
            # The capture's own selection is not the user's state.
            continue
        try:
            if sub_names:
                for sub in sub_names:
                    fcgui.Selection.addSelection(doc.Name, name, sub)
            else:
                fcgui.Selection.addSelection(doc.Name, name)
        except Exception:  # noqa: BLE001
            continue


def _fit_target_for(obj: fc.DocumentObject) -> fc.DocumentObject:
    """Return the object a capture has to SELECT (and therefore fit).

    A robot link is only a CONTAINER: a ``Cross::Link`` carries no ``Shape`` of
    its own - its geometry is drawn by the ``real_...`` ``App::Link`` inside it,
    which is the object that actually has the shape and the link's placement.
    Selecting the container gave ``Std_ViewFitSelection`` an empty bounding box,
    so the camera stayed where it was and an isolated capture of a robot link
    came out cut off (the part was photographed from inside itself). The Real
    element link is what the capture selects and fits for such a link; every
    other object is selected as it is.
    """
    if is_link(obj):
        try:
            return _find_link_real_element(obj)
        except RuntimeError:
            # A link without Real geometry draws nothing: selecting the
            # container is then the only thing there is to select.
            return obj
    return obj


def _select_for_capture(
    doc: fc.Document,
    obj: fc.DocumentObject,
    sub_path: str = '',
    clear: bool = True,
) -> bool:
    """Select ``obj`` (or one sub-element of it) for the capture.

    A selected sub-element gets the outline that a click in the 3D view
    produces, and a selection is what FreeCAD fits the camera to. The selection
    overlay itself is NOT part of the image ``saveImage()`` produces, so the
    highlight modes draw their own temporary on-top copy instead (see
    ``_add_highlight_overlay`` and ``_add_highlight_solid_overlay``).

    ``sub_path`` is the element path relative to ``obj`` (for the Real element:
    ``<inner_link>.<feature>.FaceN``).

    ``clear=False`` re-asserts an ALREADY made selection without clearing it:
    clearing and re-adding makes the highlight vanish for a moment, and if the
    pixels are read in that moment the snapshot shows no highlight at all.
    """
    if clear:
        try:
            fcgui.Selection.clearSelection(doc.Name)
        except Exception:  # noqa: BLE001
            try:
                fcgui.Selection.clearSelection()
            except Exception:  # noqa: BLE001
                pass
    if not sub_path:
        try:
            fcgui.Selection.addSelection(doc.Name, obj.Name)
        except Exception:  # noqa: BLE001
            return False
        return True
    # The 4-argument form (``x, y, z`` = the picked point) is tried FIRST: it is
    # the call that is known to resolve a sub-element of an ``App::Link`` and to
    # make the 3D view draw the element outline. The 3-argument form is the
    # fallback for objects whose view provider rejects the point. The selection
    # is NEVER cleared once it was made: a clear/re-add dance would make the
    # outline flicker and end up with no highlight at all when the second call
    # does not resolve.
    for extra in ((sub_path, 0, 0, 0), (sub_path,)):
        try:
            fcgui.Selection.addSelection(doc.Name, obj.Name, *extra)
        except Exception:  # noqa: BLE001
            continue
        return True
    try:
        fcgui.Selection.addSelection(doc.Name, obj.Name)
    except Exception:  # noqa: BLE001
        return False
    return True


def _selected_subelement_shape(
    doc: fc.Document,
    object_name: str = '',
) -> tuple[Optional[fc.DocumentObject], Any, list[str]]:
    """Return ``(object, shape, names)`` of the FIRST selected sub-element.

    ``getSelectionEx`` is the ONLY source that knows how FreeCAD itself
    resolved a path: an ``App::Link`` renumbers the faces of the linked shape,
    so ``Face14`` of a link may well be another index of ``link.Shape``. Framing
    the camera from an independently resolved shape can therefore aim at a
    DIFFERENT face than the outlined one; reading the sub-shape straight out of
    the selection makes the framed element and the highlighted element the same
    object by construction. The returned shape is in GLOBAL coordinates.
    """
    try:
        entries = fcgui.Selection.getSelectionEx(doc.Name, 0)
    except Exception:  # noqa: BLE001
        return None, None, []
    for entry in entries or []:
        if object_name and entry.ObjectName != object_name:
            continue
        subs = list(getattr(entry, 'SubObjects', []) or [])
        names = list(getattr(entry, 'SubElementNames', []) or [])
        for name, sub in zip(names, subs):
            if sub is not None:
                return entry.Object, sub, [str(name)]
        if subs:
            return entry.Object, subs[0], (
                [str(names[0])] if names else []
            )
    return None, None, []


def _pump_events(seconds: float) -> None:
    """Pump the Qt event loop for ``seconds`` so the 3D view can redraw."""
    deadline = time.monotonic() + max(0.0, seconds)
    while time.monotonic() < deadline:
        QtGui.QApplication.processEvents()
        time.sleep(0.05)


def _resolve_snapshot_objects(
    names: Optional[list[str]],
    argument: str,
) -> list[fc.DocumentObject]:
    """Resolve object identifiers (Label first, then Name) for a snapshot.

    ``argument`` names the tool argument in the error message, so the agent
    knows WHICH list holds the offending entry. Empty entries are ignored,
    duplicates dropped and the order kept.
    """
    resolved: list[fc.DocumentObject] = []
    for raw in names or []:
        name = (raw or '').strip()
        if not name:
            continue
        try:
            obj = _resolve_focus_object(name)
        except RuntimeError as exc:
            raise RuntimeError(f'{argument}: {exc}') from exc
        if not any(obj is item for item in resolved):
            resolved.append(obj)
    return resolved


def get_snapshot(
    width: int = 1024,
    height: int = 768,
    format: str = 'png',
    object_name: str = '',
    view: str = 'isometric',
    isolate_object: bool = True,
    subelement: str = '',
    gap_mm: float = _SUBELEMENT_FOCUS_GAP_MM,
    only_robot_link: bool = False,
    highlight_object: bool = False,
    keep_visible_objects: Optional[list[str]] = None,
    hide_objects: Optional[list[str]] = None,
) -> list[Any]:
    """Capture the 3D view as an image block of ``object_name`` or ``subelement``."""

    def _impl() -> list[Any]:
        if not fc.GuiUp:
            raise RuntimeError('FreeCAD GUI is not available.')
        # A capture MUST name its target: a frame of the whole scene is not a
        # snapshot of anything in particular, it cannot be highlighted and it
        # was silently returned as a plain white picture of whatever the camera
        # happened to see. The caller has to pass ``object_name`` or
        # ``subelement``; the error names both.
        if not (object_name or '').strip() and not (subelement or '').strip():
            raise ValueError(
                'get_snapshot needs a target: pass "object_name" (an object '
                'Label or Name) or "subelement" (a full '
                '"<real_link>.<inner_link>...<shape>.<FaceN>" path). A capture '
                'of the whole scene without a target is not supported.',
            )
        # Validate the requested side before touching the view: a typo must
        # reach the agent as a clear message and not change the camera at all.
        view_name = _normalize_view_name(view)
        gap = min(
            _SUBELEMENT_FOCUS_GAP_MAX_MM,
            max(_SUBELEMENT_FOCUS_GAP_MIN_MM, float(gap_mm)),
        )
        # ``isolate_object`` and ``highlight_object`` are INDEPENDENT switches
        # and they combine: isolated + highlighted puts the green ghost of the
        # target ALONE in the frame ("this part, green, and nothing else"),
        # which is what a picture of one part inside a crowded assembly needs.
        # Pass ``isolate_object=False`` to keep the neighbours and see the
        # target THROUGH them. The isolation used to be forced off whenever the
        # highlight was on, so the two could never be asked for together.
        isolate = bool(isolate_object)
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
        # Visibility of the caller's keep/hide lists, saved to restore it.
        saved_capture_visibility: dict[str, bool] = {}
        # How many highlight nodes the cleanup had to remove, so the 3D view is
        # re-rendered afterwards even when nothing else in the scene changed.
        overlays_removed = 0
        # The selection before the capture: the selection IS the highlight.
        saved_selection: list[tuple[str, list[str]]] = []
        # Line-width settings changed for a sub-element highlight.
        highlight_records: list[tuple[Any, ...]] = []
        # Set when the highlight had to be dropped because the highlighted frame
        # would not render: the picture is then returned unhighlighted and the
        # caller is told so, instead of getting a blank frame.
        highlight_skipped = False
        # The bright overlay drawn for a sub-element capture (see
        # ``_add_highlight_overlay``), removed in the ``finally`` block.
        highlight_overlay: Optional[tuple[Any, Any]] = None
        # The green ghost that STANDS IN for a whole highlighted object (see
        # ``_add_highlight_solid_overlay``), removed in the ``finally`` block.
        solid_overlay: Optional[tuple[Any, Any]] = None
        # Visibility of the object whose own drawing the ghost replaces (see
        # ``_hide_highlight_source``), restored in the ``finally`` block.
        saved_highlight_visibility: dict[str, bool] = {}
        # Axis labels added for the capture, removed right after it.
        added_axis_labels: list[tuple[Any, Any]] = []
        # The joint whose axes get labelled, if any.
        joint_obj: Optional[fc.DocumentObject] = None
        # The object to frame and the sub-element to aim at, if any.
        focus_obj: Optional[fc.DocumentObject] = None
        subelement_point: Optional[Any] = None
        subelement_geom: dict[str, Any] = {}
        # The object a selection is put on and the element path on it. A
        # sub-element is selected on the Real element link, so the outline
        # follows THAT face/edge/vertex and not the whole link.
        select_obj: Optional[fc.DocumentObject] = None
        select_sub = ''
        selection_changed = False
        # Name of the object the CAPTURE selected itself (see
        # ``_select_for_capture``). ``_restore_selection`` drops exactly that
        # object from the restored set, so a capture-made selection can never
        # feed itself into the next snapshot. A plain non-isolated capture
        # selects NOTHING (it would tint the part blue), so an object the USER
        # had picked stays picked - hence the value is filled in per branch
        # instead of being derived from ``select_obj`` at restore time.
        captured_select_name = ''
        # The coin node an isolated capture is fitted to (see
        # ``_capture_fit_node``); ``None`` means the fit used the selection.
        capture_fit_node: Any = None
        # The caller's lists, resolved once (Labels first, then Names).
        keep_objs = _resolve_snapshot_objects(
            keep_visible_objects, 'keep_visible_objects',
        )
        hide_objs = _resolve_snapshot_objects(hide_objects, 'hide_objects')
        try:
            # A leftover from an EARLIER capture is removed BEFORE anything is
            # drawn or measured: the cleanup of that capture could have lost the
            # node (a redraw replaced the graph it hung in), and the node then
            # kept the green faces, edges and vertex dots on the part in every
            # later picture until the project was reloaded. Purging here makes a
            # stale highlight impossible to see again, whatever happened before.
            try:
                overlays_removed = _purge_highlight_overlays()
            except Exception:  # noqa: BLE001 - a purge must never break a capture.
                overlays_removed = 0
            # The user's own selection is saved FIRST: resolving a sub-element
            # goes through the measurement reference, which selects the element
            # to read its shape and CLEARS the selection afterwards. A snapshot
            # must never clear what the user picked, so the state is taken
            # before anything else touches the selection, and it is restored in
            # the ``finally`` block.
            saved_selection = _selected_entries(doc)
            # Hide the sensors' field-of-view zones BEFORE the fit: they are
            # large translucent volumes that cover the parts and the joint axes
            # and that would inflate the bounding box the camera is fitted to.
            # Their visibility is saved and restored in the ``finally`` block.
            saved_fov_visibility = _hide_sensor_fovs(doc)
            if subelement:
                # A close-up of ONE face/edge/vertex/LCS: resolve its point
                # first, then frame the link that owns it. Fitting the view to a
                # link always frames the WHOLE link, so the distance is computed
                # from the ELEMENT's own size afterwards (about 40 % of the
                # frame) instead.
                focus_obj, subelement_point, subelement_geom = (
                    _subelement_focus_object(doc, subelement, only_robot_link)
                )
                select_sub = str(subelement_geom.get('subelement', '') or '')
                select_obj = doc.getObject(
                    str(subelement_geom.get('object', '') or ''),
                )
            elif object_name:
                focus_obj = _resolve_focus_object(object_name)
                if only_robot_link:
                    # Capture the DYNAMIC link of the robot link: that
                    # ``real_...`` link carries the link's own placement, while
                    # the source body is shared and hidden.
                    focus_obj = _robot_link_dynamic_object(doc, focus_obj)
            if select_obj is None:
                select_obj = focus_obj
            if select_obj is not None and not select_sub:
                # A robot link is captured THROUGH its Real element: the
                # ``real_...`` link is the object that owns the shape and the
                # link's placement, so THAT is what gets selected, fitted and
                # highlighted. Selecting the ``Cross::Link`` container itself
                # gave the fit an empty bounding box - the camera stayed where it
                # was and an isolated capture of a robot link came out cut off.
                select_obj = _fit_target_for(select_obj)
            # The focus and everything the caller wants in the frame stay
            # visible in every mode; a container part is kept whole through
            # ``_keep_visible_tree`` (its subtree and its ancestors).
            keep_names: set[str] = set()
            for obj in keep_objs:
                keep_names |= _keep_visible_tree(obj)
            if focus_obj is not None:
                keep_names.add(focus_obj.Name)
                # The captured object may be HIDDEN in the document (a link
                # whose Real element the user hid, a body whose Tip is off):
                # hiding it must not silently produce a picture of the rest of
                # the scene. It is shown for the capture, together with the tree
                # that carries its geometry, and hidden again in the ``finally``
                # block because its previous state was saved.
                _record_visibility(
                    saved_capture_visibility,
                    _show_capture_target(focus_obj),
                )
            if not isolate:
                # A non-isolated capture shows the target INSIDE the project, so
                # EVERY link has to draw — together with the ``Tip`` of the body
                # behind it. A ``Cross::Link`` draws through the ``real_...``
                # element links in its ``Group``, and those element links are
                # normally HIDDEN in the document (only the link's
                # ``ShowReal`` flag is on). Showing the focus alone therefore
                # produced a picture of the focus plus whatever happened to be
                # visible already — e.g. the chassis with all four wheels
                # missing, while a capture of the wheel's source object showed
                # them.
                #
                # Each link is shown through the same helper as the focus, so its
                # containers and the ``Tip`` the geometry lives in are shown too,
                # and the previous state is saved and restored in the
                # ``finally`` block. ``hide_objects`` is applied afterwards, so
                # an explicit hide still wins.
                for link in _iter_document_objects(doc):
                    if not is_link(link):
                        continue
                    _record_visibility(
                        saved_capture_visibility,
                        _show_capture_target(link),
                    )
            # ``hide_objects`` is explicit, so it is honoured in EVERY mode; the
            # focus and the keep list can never be hidden by it.
            if hide_objs:
                _record_visibility(
                    saved_capture_visibility,
                    _hide_snapshot_objects(doc, hide_objs, keep=keep_names),
                )
            if keep_objs:
                # A keep object the user had hidden is SHOWN for the capture
                # and hidden again in the ``finally`` block.
                _record_visibility(
                    saved_capture_visibility,
                    _show_snapshot_objects(keep_objs),
                )
            if focus_obj is not None and is_joint(focus_obj):
                # The joint is always the one whose axes get labelled; the
                # hiding of the other joints obeys ``isolate_object``.
                joint_obj = focus_obj
                if isolate:
                    # Show ONLY the requested joint: hide every other joint in
                    # the document so the requested joint's axes are not
                    # obscured. The previous visibility is saved and restored in
                    # the ``finally`` block below. A joint has no shape to
                    # isolate around, so ``isolate_object`` is what is checked
                    # here; with ``isolate_object=False`` NO joint is hidden, so
                    # the target is seen through the rest of the scene.
                    for other in doc.Objects:
                        other_vo = getattr(other, 'ViewObject', None)
                        if other_vo is None or not is_joint(other):
                            continue
                        if other.Name in keep_names:
                            continue
                        saved_joint_visibility[other.Name] = other_vo.Visibility
                        other_vo.Visibility = (other.Name == focus_obj.Name)
            elif focus_obj is not None and isolate:
                # Targeted capture of a part/link: hide every unrelated object
                # so the frame shows the part alone. Its own subtree and its
                # parents stay visible (see ``_isolate_object``).
                saved_isolation_visibility = _isolate_object(
                    doc, focus_obj, keep_extra=keep_names,
                )
            # ``fit_to_selection`` decides which fit this capture needs, and the
            # rule is "fit what is on screen".
            #
            # Fitting the camera to the target alone is only correct when the
            # capture ISOLATED it and nothing else is left in the frame. As soon
            # as other objects stay visible - when the caller passes
            # ``isolate_object=False``, which is what the highlight mode needs to
            # show the target THROUGH its neighbours - that fit parks the camera
            # so close to the (usually much smaller) target that it ends up
            # INSIDE the surrounding parts. Their near faces are then cut by the
            # near clipping plane and are drawn as flat colour fields with the
            # geometry missing: the object looks "not fully drawn". Fitting the
            # whole scene keeps every visible object complete.
            #
            # Isolation and highlight are independent, so isolated + highlighted
            # DOES fit the selection: the green ghost is then the only thing in
            # the frame and must fill it.
            #
            # The solid-highlight condition is spelled out here (instead of
            # reusing ``solid_highlight`` below) because it is needed BEFORE that
            # variable is assigned further down the function.
            highlight_solid = (
                highlight_object and not select_sub and select_obj is not None
            )
            fit_to_selection = focus_obj is not None and isolate
            if focus_obj is not None:
                # Frame the object: select it, then fit what is on screen.
                # ``fit_to_selection`` (see above) picks between
                # ``ViewSelection`` - Std_ViewFitSelection, correct when the
                # target was isolated - and ``ViewFit``, which frames the whole
                # scene and is required as soon as its neighbours stay visible.
                # The selection is not part of ``saveImage()``'s render, so in
                # the highlight mode the hover look is painted separately, right
                # before the pixels are read.
                # The user's own selection was saved before the target was
                # resolved (see the start of the ``try`` block) and is restored
                # in the ``finally`` block.
                if select_obj is not None and select_sub:
                    # A selected sub-element gets the outline that a click in
                    # the 3D view produces; the outline is made 3 px wide and
                    # the previous setting is restored in the ``finally`` block.
                    # The geometry used for the camera and for the drawn overlay
                    # stays the one ``_measure_reference`` resolved and verified
                    # (its ``area``/``axis`` were reported to the caller): the
                    # selection is only the GUI highlight and is NOT re-read,
                    # because that read is what used to swap in the whole part.
                    highlight_records = _apply_highlight_line_width([select_obj])
                    selection_changed = _select_for_capture(
                        doc, select_obj, select_sub,
                    )
                    if selection_changed:
                        # This selection is the capture's own; the restore must
                        # drop it instead of re-applying it.
                        captured_select_name = _obj_name(select_obj)
                    fcgui.SendMsgToActiveView('ViewSelection')
                elif fit_to_selection:
                    # An ISOLATED capture frames exactly one object, and that
                    # object is ``select_obj``: for a robot link its ``real_...``
                    # link, never the ``Cross::Link`` container. The container's
                    # bounding box spans its whole expanded source tree (for an
                    # imported part: the ``App::Part`` origin and datum planes),
                    # so fitting the container framed the part far too small and
                    # off centre.
                    #
                    # The fit is done on the object's own COIN NODE instead of on
                    # a selection: selecting the Real element makes FreeCAD draw
                    # the whole part in the theme's selection colour (blue) and
                    # that colour IS in the picture, so a plain capture came back
                    # tinted. Fitting the node leaves the selection untouched and
                    # still uses the bounding box of what is on screen.
                    capture_fit_node = _capture_fit_node(select_obj or focus_obj)
                    if capture_fit_node is None or not _fit_camera_on_node(
                        view3d, capture_fit_node, width, height,
                    ):
                        # No node to fit: fall back to the selection of the
                        # object, which is what the capture used before. The
                        # selection is then also the fit reference of the retries
                        # below, so the node is cleared.
                        capture_fit_node = None
                        selection_changed = _select_for_capture(
                            doc, select_obj or focus_obj,
                        )
                        if selection_changed:
                            captured_select_name = _obj_name(
                                select_obj or focus_obj,
                            )
                        fcgui.SendMsgToActiveView('ViewSelection')
                else:
                    # Nothing is isolated, so the whole scene is framed and the
                    # target is NOT selected: FreeCAD draws a selected object in
                    # the theme's selection colour (blue faces and BLUE VERTEX
                    # DOTS), and that colour IS part of the frame ``saveImage()``
                    # reads back. Selecting the target for a plain capture
                    # (``isolate_object=False``, ``highlight_object=False``) is
                    # what put the blue vertex markers on the part that was
                    # asked to look normal; the isolated branch avoids the same
                    # tint by fitting the object's coin node instead of selecting
                    # it (see ``_capture_fit_node``). ``ViewFit`` needs no
                    # selection at all, and the modes that really need the
                    # outline (sub-element / highlight) make their own selection
                    # above and below. Any selection standing in the view is
                    # cleared for the moment of the capture so the user's own
                    # pick cannot tint the picture either; it is put back in the
                    # ``finally`` block.
                    try:
                        fcgui.Selection.clearPreselection()
                    except Exception:  # noqa: BLE001 - older API.
                        pass
                    # ``selection_changed`` is set only when something really
                    # was selected: it drives the redraw in the ``finally``
                    # block, which is needed to show the user's selection again
                    # after ``_restore_selection`` puts it back.
                    try:
                        selection_changed = bool(
                            fcgui.Selection.getSelection(doc.Name),
                        )
                        fcgui.Selection.clearSelection(doc.Name)
                    except Exception:  # noqa: BLE001 - older API.
                        try:
                            selection_changed = bool(fcgui.Selection.getSelection())
                            fcgui.Selection.clearSelection()
                        except Exception:  # noqa: BLE001
                            selection_changed = False
                    fcgui.SendMsgToActiveView('ViewFit')
            else:
                # Fit the view to the scene so the whole robot is visible.
                fcgui.SendMsgToActiveView('ViewFit')

            # Focus FIRST, turn the camera SECOND: the view-change command may
            # only be issued one second after the focus, otherwise the 3D view
            # is still applying the selection and drops the orientation. The
            # fit has already set the distance and the target; the orientation
            # only rotates the camera around them.
            QtGui.QApplication.processEvents()
            _pump_events(
                _SNAPSHOT_FIT_SETTLE_S if focus_obj is not None else 0.2,
            )
            _apply_view_orientation(view3d, view_name)
            if subelement_point is not None:
                # The side is set now, so its direction can be used: the camera
                # slides along it until the ELEMENT fills about 40 % of the
                # frame and never enters the element's bounding box.
                _pump_events(_SNAPSHOT_VIEW_SETTLE_S)
                _frame_camera_on_subelement(
                    view3d,
                    subelement_point,
                    subelement_geom.get('shape'),
                    gap,
                )
            QtGui.QApplication.processEvents()
            if (
                saved_joint_visibility
                or saved_fov_visibility
                or saved_isolation_visibility
                or saved_capture_visibility
                or subelement_point is not None
                or highlight_object
                or selection_changed
            ):
                # The visibility, the highlight or the camera was just changed:
                # pump the Qt event loop so the 3D view finishes rendering
                # before the capture. Without this the image may still show the
                # previous state.
                _pump_events(_SNAPSHOT_ZOOM_SETTLE_S)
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
            if select_obj is not None and (select_sub or highlight_object):
                # Re-assert the selection RIGHT BEFORE the pixels are read: the
                # camera work above rebuilds the 3D view and FreeCAD drops the
                # selection overlay in that rebuild. The SAME selection is added
                # again (it is not cleared, see
                # ``_select_for_capture(clear=False)``).
                if _select_for_capture(doc, select_obj, select_sub, clear=False):
                    # The selection really is the capture's highlight now, so
                    # the user's own selection must be put back afterwards.
                    selection_changed = True
                    captured_select_name = _obj_name(select_obj)
            # Same condition the capture's fit was chosen with, above.
            solid_highlight = highlight_solid
            if (
                highlight_object
                and select_sub
                and subelement_geom.get('shape') is not None
            ):
                # The selection overlay is NOT reliably part of ``saveImage``'s
                # offscreen render: the element is marked in the GUI and the
                # picture comes out unmarked. The element itself is therefore
                # drawn into the scene graph as a bright overlay for the moment
                # of the capture and removed again in the ``finally`` block.
                #
                # ``highlight_object`` decides whether that happens at all: a
                # plain sub-element capture selects the feature (needed for the
                # framing fit) but must photograph it with its OWN colour, so
                # the bright green overlay is added only on request.
                highlight_overlay = _add_highlight_overlay(
                    view3d, subelement_geom.get('shape'),
                )
            if solid_highlight:
                # A selected object is drawn with the theme's selection overlay,
                # which is NOT part of ``saveImage()``'s offscreen render: the
                # object is highlighted in the GUI and the picture comes out
                # unmarked. The object is therefore shown the way FreeCAD shows a
                # HOVERED object: a translucent copy of its geometry is put ON TOP
                # of the scene (``SoAnnotation``, the LAST child of the viewer's
                # graph), so the parts standing in front of it no longer hide it.
                #
                # The on-top copy IS the highlight: it is built from the shape
                # (not from the live view provider nodes, which every redraw
                # replaces) and it is removed again by identity, by tag and by
                # the registry sweep, so it cannot outlive the capture.
                #
                # The copy must be the ONLY drawing of the object: it is
                # translucent, so with the object's own opaque grey faces behind
                # it the picture read as a green film LAID OVER an unchanged
                # part instead of the part turned green and see-through. The
                # object's own drawing is therefore switched off (a mere
                # ``Visibility`` flag, no colour, no transparency and no
                # per-face material - an imported STEP part cannot be left
                # tinted) and the copy becomes the object in the picture.
                #
                # It is built BEFORE the redraw below, never after it. Modifying
                # the graph and reading the pixels in the same breath is what made
                # the frame come out blank: the view was told to redraw while the
                # copy was still missing, and ``saveImage()`` was then called on a
                # graph the renderer had not drawn yet. The order is always
                # "change the graph, let it settle, then capture".
                if solid_overlay is None:
                    solid_overlay = _add_highlight_solid_overlay(
                        view3d, select_obj,
                    )
                    if solid_overlay is not None:
                        # No copy means no stand-in: hiding the object then
                        # would remove it from the picture altogether.
                        saved_highlight_visibility = _hide_highlight_source(
                            select_obj,
                        )
            # The fit reference of the redraw kicks below (the first one and every
            # retry must repeat the SAME fit, otherwise the frame that finally
            # renders is framed differently from the one that was asked for).
            #
            # A solid ghost is the only drawing of the object - the object's own
            # drawing is switched off - so a selection of it has an empty box and
            # the fit would silently leave the camera where it was. The ghost's
            # coin node IS the thing on screen and is therefore the fit node, but
            # ONLY for an ISOLATED capture: the ghost then is the whole frame.
            #
            # With ``isolate_object=False`` the neighbours stay visible and ARE
            # part of the picture, so fitting the (usually much smaller) target
            # parks the camera so close to it that the near clipping plane cuts
            # the surrounding parts: their front is sliced away and they are
            # drawn as flat colour fields, while the target is seen "through"
            # them. Fitting the whole scene keeps every visible object complete
            # and still shows the ghost through the parts in front of it, which
            # is what the highlight mode is for.
            kick_fit_node = (
                solid_overlay[1]
                if solid_overlay is not None and isolate
                else capture_fit_node
            )
            if highlight_overlay is not None or select_sub or solid_highlight:
                # The graph was just changed (overlay added). Let it settle AND
                # make the view render a frame: ``updateGui()`` alone does not
                # wake an idle render loop, so the offscreen buffer can stay
                # empty and the capture would read one flat colour.
                #
                # ``fit_to_selection`` is passed through so the kick repeats the
                # SAME fit the capture itself asked for. Re-fitting on the
                # selection here would undo the whole-scene fit of the highlight
                # mode and push the camera back inside the surrounding parts.
                #
                # The sub-element framing computed above is deliberately NOT
                # re-applied after this kick: moving the camera twice in a row
                # (fit, then slide) leaves the render loop without a valid frame
                # and the capture comes out blank, which is worse than a wider
                # picture. The retry below re-applies it only when a frame really
                # failed to render.
                _kick_view_redraw(
                    view3d,
                    fit_to_selection,
                    # ``kick_fit_node`` is the ghost's node for an isolated
                    # capture and the node the capture fitted in the first place
                    # otherwise (``None`` = fit the whole scene, which is what a
                    # non-isolated capture needs, see above).
                    fit_node=kick_fit_node,
                    width=width,
                    height=height,
                    # A sub-element capture has already AIMED the camera at the
                    # element; this kick only has to make the view render that
                    # frame. ANY fit issued here throws the placement away
                    # (``ViewFit`` for a non-isolated capture reframes the whole
                    # scene, which left the element a 4-pixel speck and its green
                    # mark invisible), and nothing re-applies the framing unless
                    # the frame happens to come out unusable. So the fit is
                    # switched off for a sub-element and kept for everything else.
                    refit=subelement_point is None,
                )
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
                blank = True
                # ``settled`` stays False until a frame is proven complete: a
                # frame that is not flat can still be half drawn, so "not blank"
                # is not enough on its own.
                settled = False
                # Six attempts: the first offscreen render after the scene graph
                # was modified regularly comes out empty, and each attempt has to
                # force a redraw of its own, so a single retry is not enough.
                capture_attempts = 6
                for attempt in range(capture_attempts):
                    # The clipping planes are re-derived from the scene RIGHT
                    # BEFORE every read: a fit (the capture's own, or the one
                    # the kick repeats) sets them from the box it framed, so the
                    # far plane can end up inside the surrounding parts and a
                    # distant corner is then simply not drawn. See
                    # ``_relax_camera_clipping``.
                    try:
                        _relax_camera_clipping(view3d)
                    except Exception:  # noqa: BLE001 - never break a capture.
                        pass
                    view3d.saveImage(save_path, width, height, 'White')
                    if not os.path.isfile(save_path) or os.path.getsize(save_path) == 0:
                        raise RuntimeError('Failed to capture the 3D view.')
                    with open(save_path, 'rb') as f:
                        data = f.read()
                    blank = _is_blank_image(save_path)
                    if not blank and _frame_is_settled(
                        view3d, width, height, format, save_path,
                    ):
                        # Not flat AND reproduced exactly by the next render:
                        # the render loop has finished this frame. A frame that
                        # is merely not flat can still be HALF DRAWN, with flat
                        # regions where geometry is missing, so the extra render
                        # is what makes the picture trustworthy.
                        settled = True
                        break
                    # The frame is unusable: either flat, or still being drawn.
                    # The view is woken
                    # up the way a manual re-run wakes it - by re-issuing the
                    # view command, which really redraws the view, because an
                    # idle render loop ignores ``updateGui()`` alone. The fit is
                    # repeated on the SAME selection, so the framing stays the
                    # one the capture computed and the camera direction is kept.
                    #
                    # Calling ``redraw()`` / ``update()`` on the view itself is
                    # NOT an option: that made the view stop rendering
                    # ALTOGETHER - plain, non-highlighted captures came back
                    # blank afterwards as well.
                    #
                    # The overlay is deliberately NOT rebuilt here. Rebuilding it
                    # modifies the scene graph, and a graph that was just modified
                    # is exactly the state that renders blank; doing that before
                    # every attempt kept the view permanently one frame behind. The
                    # overlay of the first attempt stays in the graph, so the
                    # attempt that finally renders already carries the highlight.
                    _kick_view_redraw(
                        view3d,
                        fit_to_selection,
                        # The SAME fit reference as the first kick: a retry must
                        # not swap a whole-scene fit for a target-only one (that
                        # is what cut the neighbours away) nor the other way
                        # round.
                        fit_node=kick_fit_node,
                        width=width,
                        height=height,
                        # Same rule as the first kick: a sub-element capture
                        # keeps the camera it placed on the element instead of
                        # having a fit throw it away.
                        refit=subelement_point is None,
                    )
                    # No framing is re-applied after this kick. A kick that
                    # FITTED something only did so for a capture WITHOUT a
                    # sub-element, and ``_restore_capture_framing`` is a no-op
                    # there. A sub-element capture had its fit switched off
                    # above, so the camera was never moved away from the
                    # placement computed for the element, and re-applying that
                    # framing would be a SECOND camera move in a row - the
                    # state that leaves the render loop without a valid frame.
                    if blank and _render_probe(view3d, width, height, format):
                        # The scene DOES render - only the highlighted frame is
                        # flat, so the overlay itself is the reason. Dropping it
                        # is better than returning a white picture, and the
                        # caller is told that the picture has no highlight.
                        if solid_overlay is not None or highlight_overlay is not None:
                            _remove_highlight_overlay(solid_overlay)
                            solid_overlay = None
                            _remove_highlight_overlay(highlight_overlay)
                            highlight_overlay = None
                            if saved_highlight_visibility:
                                # The ghost was the ONLY drawing of the object,
                                # so dropping it without showing the object
                                # again would return a picture with the target
                                # missing. It is shown as it normally looks, and
                                # the ``finally`` block restores the state from
                                # before the capture.
                                _restore_view_visibilities(
                                    doc, saved_highlight_visibility,
                                )
                                saved_highlight_visibility = {}
                            highlight_skipped = True
                if blank or not settled:
                    # A frame that is flat, or that is still changing while it is
                    # drawn, carries no usable picture of the part: returning it
                    # would let the caller believe the capture succeeded. The
                    # reason is reported instead.
                    raise RuntimeError(
                        'The 3D view did not render a complete frame '
                        f'{capture_attempts} times in a row for '
                        f'"{_obj_name(select_obj)}": it came out blank, or it '
                        'kept changing while it was drawn. Re-run the capture; '
                        'if it keeps failing, open the 3D view of the document '
                        'and check that the target is not fully hidden.'
                    )
            finally:
                # The image has been read into ``data``; the temporary file is
                # only the transport. Its deletion is DISABLED for now, so the
                # PNGs stay in /tmp and can be inspected after a capture.
                try:
                    pass
                    # os.remove(save_path)
                except OSError:
                    pass
        finally:
            # Remove the axis labels so the joint's axes are back to their
            # normal state (no letters) after the snapshot.
            _remove_joint_axis_labels(added_axis_labels)
            # The overlay drawn on the element exists only for this capture.
            _remove_highlight_overlay(highlight_overlay)
            # The on-top copy of the whole highlighted object is temporary too.
            _remove_highlight_overlay(solid_overlay)
            # Everything above removes ONE node each. A redraw or a retry can
            # leave a tagged node behind (the highlight that "stayed green" over
            # the part AFTER the snapshot), so EVERY view graph is swept as well,
            # independently of which of the two overlays was built - the node may
            # hang in a graph other than the one the capture started with.
            try:
                overlays_removed = _purge_highlight_overlays()
            except Exception:  # noqa: BLE001 - the sweep must never break cleanup.
                pass
            # Nothing of the whole-object highlight has to be restored: the
            # highlight is a temporary on-top copy of the geometry (removed
            # above), and the object's own appearance was never changed.
            # The 3 px outline of the sub-element capture is temporary: the
            # width setting from before the snapshot is put back.
            if highlight_records:
                _restore_highlight_line_width(highlight_records)
            # Restore the joints', the sensor zones', the isolated objects' and
            # the caller's keep/hide lists' visibility to the state before the
            # snapshot (whether the capture succeeded or not).
            _restore_view_visibilities(
                doc,
                {
                    # The ghost's record is merged FIRST, so the records below
                    # override it: an object the caller had hidden was shown for
                    # the capture, and ``saved_capture_visibility`` carries that
                    # original state, which must win over the "it was visible
                    # when the ghost hid it" entry.
                    **saved_highlight_visibility,
                    **saved_joint_visibility,
                    **saved_fov_visibility,
                    **saved_isolation_visibility,
                    **saved_capture_visibility,
                },
            )
            # The selection was the highlight: put the user's own selection back,
            # so a snapshot never changes what is picked in the tree. This is done
            # UNCONDITIONALLY: ``selection_changed`` only records what the
            # selection calls REPORTED, and a call that returned ``False`` while
            # still selecting the target left the object selected - FreeCAD then
            # keeps drawing its green preselection edges and vertex dots over the
            # part, which looked exactly like a highlight that was never removed.
            # ``_restore_selection`` clears the selection itself (also when the
            # user had nothing selected), so the target cannot stay picked.
            _restore_selection(
                doc,
                saved_selection,
                captured_select_name,
            )
            if (
                saved_highlight_visibility
                or saved_joint_visibility
                or saved_fov_visibility
                or saved_isolation_visibility
                or saved_capture_visibility
                or added_axis_labels
                or highlight_records
                or selection_changed
                or overlays_removed
            ):
                # Refresh the view so the restored state is shown immediately.
                # A removed overlay disappears from the SCREEN only after another
                # redraw, and the screen is what the user looks at: the graph was
                # clean while the green faces, edges and vertex dots stayed drawn
                # until the project was reloaded. ``updateGui`` re-renders the 3D
                # views, so the restored colours are shown right away.
                try:
                    fcgui.updateGui()
                except Exception:  # noqa: BLE001 - best effort redraw.
                    pass
                _pump_events(_SNAPSHOT_ZOOM_SETTLE_S)
                QtGui.QApplication.processEvents()
        return _snapshot_content_blocks(
            width,
            height,
            format,
            data,
            view_name,
            note=(
                'NOTE: the highlight could not be drawn - the highlighted frame '
                'did not render, so this picture is returned without it.'
                if highlight_skipped
                else ''
            ),
        )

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

#: The instruction set lives entirely in ``_INSTRUCTIONS_BY_TOPIC`` (see below):
#: ``approach_to_work`` is the opening topic that carries the mode and the hard
#: gates, so there is no separate module-level header.

# ---------------------------------------------------------------------------
# Executing modelling code in the active document
# ---------------------------------------------------------------------------


def _console_text() -> str:
    """Return the current FreeCAD console log (best effort).

    Modelling scripts report warnings and non-fatal errors through the console;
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
    """Return the globals used to run modelling code.

    The code is an ordinary FreeCAD script: it needs the usual modules and a
    ``doc`` bound to the ACTIVE document, because the scripts are written
    against ``FreeCAD.ActiveDocument``.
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
    """Run modelling code unchanged in the active document, in one transaction."""
    code_text = (code or '').strip()
    if not code_text:
        raise RuntimeError('The "code" argument must not be empty.')

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
        before = {getattr(obj, 'Name', '') for obj in _iter_document_objects(doc)}
        console_before = _console_text()
        transaction = (name or 'Part').strip() or 'Part'
        doc.openTransaction(transaction)
        committed = False
        try:
            exec(compile(code_text, '<modelling code>', 'exec'), _code_exec_namespace(doc))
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

        # A script builds the view providers from scratch as well, so a body it
        # creates can come in with a HIDDEN ``Tip`` and then looks EMPTY in the
        # 3D view and in every snapshot. Its features can also land at the ROOT
        # of the construction tree because the tree does not rebuild the new
        # branch. Both are fixed before the part is handed to the caller.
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


# ---------------------------------------------------------------------------
# Agent-written code: creation and modification
# ---------------------------------------------------------------------------

#: Transaction label of ``create_object``.
_CREATE_OBJECT_TRANSACTION = 'MCP: create_object'

#: Transaction label of ``modify_object``.
_MODIFY_OBJECT_TRANSACTION = 'MCP: modify_object'


def _document_object_names(doc: fc.Document) -> set[str]:
    """Return the Names of every object of ``doc``, nested ones included."""
    names: set[str] = set()
    for obj in _iter_document_objects(doc):
        name = _obj_name(obj)
        if name:
            names.add(name)
    return names


def _document_object_states(doc: fc.Document) -> dict[str, frozenset[str]]:
    """Return the ``State`` markers of every object of ``doc``, keyed by Name.

    An edited object gains a marker (``Touched``), so comparing this map before
    and after a script tells whether the script changed anything at all.
    """
    states: dict[str, frozenset[str]] = {}
    for obj in _iter_document_objects(doc):
        name = _obj_name(obj)
        if not name:
            continue
        try:
            states[name] = frozenset(
                str(item) for item in (getattr(obj, 'State', None) or [])
            )
        except Exception:  # noqa: BLE001 - a dead object has no readable state.
            states[name] = frozenset()
    return states


def _run_agent_code(
    code: str,
    transaction: str,
    require_creation: bool,
) -> dict[str, Any]:
    """Run agent-supplied FreeCAD Python in the active document.

    Shared implementation of ``create_object`` (``require_creation=True``) and
    ``modify_object`` (``require_creation=False``). The script runs unchanged in
    ONE transaction on the main GUI thread; the call NEVER raises, it always
    answers with a JSON object the agent can read:

    - on success ``{'success': True, 'status': 'executed', 'action', 'document',
      'transaction', 'object_count', 'created', 'tips_made_visible', 'message',
      'console_output'}``, where ``action`` is ``'created'`` or ``'modified'``
      and ``created`` describes the objects the script added;
    - on failure ``{'success': False, 'error', 'traceback', 'console_output'}``,
      so the agent sees the Python error and can correct the code. The
      transaction is ABORTED in that case.

    The scope of the call is enforced as well: ``create_object`` must add at
    least one object, ``modify_object`` must not add any. When the code does the
    wrong thing the transaction is ABORTED, so a wrongly-scoped run leaves the
    document exactly as it was.
    """
    code_text = (code or '').strip()
    if not code_text:
        return {
            'success': False,
            'error': 'The "code" argument must contain FreeCAD Python code.',
        }

    def _impl() -> dict[str, Any]:
        try:
            doc = _active_doc()
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            return {
                'success': False,
                'error': f'{type(exc).__name__}: {exc}',
            }

        before = _document_object_names(doc)
        console_before = _console_text()
        doc.openTransaction(transaction)
        try:
            exec(
                compile(code_text, f'<{transaction}>', 'exec'),
                _code_exec_namespace(doc),
            )
            doc.recompute()
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            import traceback as tb

            try:
                doc.abortTransaction()
            except Exception:  # noqa: BLE001 - nothing to roll back.
                pass
            return {
                'success': False,
                'error': f'{type(exc).__name__}: {exc}',
                'traceback': tb.format_exc(),
                'console_output': _console_text()[len(console_before):],
            }

        new_objects = [
            obj for obj in _iter_document_objects(doc)
            if _obj_name(obj) and _obj_name(obj) not in before
        ]

        def _roll_back(message: str) -> dict[str, Any]:
            try:
                doc.abortTransaction()
            except Exception:  # noqa: BLE001 - nothing to roll back.
                pass
            return {
                'success': False,
                'error': message,
                'console_output': _console_text()[len(console_before):],
            }

        if require_creation and not new_objects:
            return _roll_back(
                'The code ran but created no object. create_object is for '
                'creating objects only; change an existing object with '
                'modify_object.',
            )
        if not require_creation and new_objects:
            names = ', '.join(_obj_name(obj) for obj in new_objects[:5])
            return _roll_back(
                f'The code created {len(new_objects)} object(s) ({names}). '
                'modify_object is for changing existing objects only; create '
                'objects with create_object.',
            )

        doc.commitTransaction()
        tips_restored: list[str] = []
        if new_objects:
            # A script that builds a body from scratch can leave its Tip hidden,
            # which makes the part draw nothing in the 3D view and snapshots.
            tips_restored = _restore_imported_view_state(new_objects)

        object_count = len(_document_object_names(doc))
        created = [_obj_basic_info(obj) for obj in new_objects]
        if created:
            names = ', '.join(
                str(info.get('Label') or info.get('Name')) for info in created
            )
            message = (
                f"Created {len(created)} object(s) in '{doc.Name}' "
                f'({names}); the document now holds {object_count} object(s).'
            )
        else:
            message = (
                f"Modification applied to '{doc.Name}'; the document holds "
                f'{object_count} object(s).'
            )
        return {
            'success': True,
            'status': 'executed',
            'action': 'created' if require_creation else 'modified',
            'document': doc.Name,
            'transaction': transaction,
            'object_count': object_count,
            'created': created,
            'tips_made_visible': tips_restored,
            'message': message,
            'console_output': _console_text()[len(console_before):],
        }

    return run_on_main_thread(_impl)


def create_object(code: str) -> dict[str, Any]:
    """Run FreeCAD Python that CREATES objects; one transaction, aborts when nothing is added."""
    return _run_agent_code(
        code, _CREATE_OBJECT_TRANSACTION, require_creation=True,
    )


def modify_object(code: str) -> dict[str, Any]:
    """Run FreeCAD Python that MODIFIES existing objects; aborts when the code adds one."""
    return _run_agent_code(
        code, _MODIFY_OBJECT_TRANSACTION, require_creation=False,
    )


#: Transaction label of ``get_objects_info_via_api``.
_GET_INFO_TRANSACTION = 'MCP: get_objects_info_via_api'

#: Code fragments that are too heavy for the synchronous GUI-thread read tool.
#: Each entry pairs the forbidden fragment with the advice returned to the agent
#: so it can rewrite the snippet instead of freezing FreeCAD.
_FORBIDDEN_CODE_FRAGMENTS: tuple[tuple[str, str], ...] = (
    (
        '.isInside',
        '.isInside is a heavy solid-membership test that freezes FreeCAD when '
        'it runs synchronously in the GUI thread. Use a cheap alternative '
        'instead: a direct comparison against the obj.Shape.BoundBox '
        'coordinates (bb.XMin <= p.x <= bb.XMax and the same for Y and Z).',
    ),
    (
        '.common(',
        '.common(...) is a boolean solid intersection: it builds a new shape '
        'and freezes FreeCAD when it runs synchronously in the GUI thread. Use '
        'a cheap alternative instead: a direct comparison against the '
        'obj.Shape.BoundBox coordinates of the two bodies.',
    ),
    (
        '.distToShape(',
        '.distToShape(...) compares every face pair of the two shapes, so its '
        'cost grows with the PRODUCT of the face counts and it freezes FreeCAD '
        'when it runs synchronously in the GUI thread (measured: minutes on a '
        'detailed part). Use a cheap alternative instead: a direct comparison '
        'against the obj.Shape.BoundBox coordinates (bb.XMin/bb.XMax, '
        'bb.YMin/bb.YMax, bb.ZMin/bb.ZMax) to test a point or to test whether '
        'two envelopes are apart.',
    ),
)


def _fragment_pattern(fragment: str) -> re.Pattern[str]:
    """Compile ``fragment`` as a whole attribute path, tolerant of spaces.

    A leading-dot fragment such as ``.isInside`` matches any attribute access —
    ``obj.Shape.isInside``, ``myShape.isInside``, ``obj.Shape . isInside`` and a
    line-continued ``obj.Shape.\\`` + newline + ``isInside`` — while a bare name
    without the dot does not.

    A fragment that ends with a call parenthesis such as ``.common(`` keeps that
    parenthesis as a separate, whitespace-tolerant suffix, so ``obj.Shape.common(x)``
    and ``obj.Shape . common (x)`` both match. The trailing ``(?!\\w)`` guard is
    added only when the fragment ends with a word character, because after a call
    parenthesis the next character is the argument.
    """
    path, _, suffix = fragment.partition('(')
    parts = [re.escape(part) for part in path.split('.') if part]
    separator = r'\s*\.\s*\\?\s*'
    body = separator.join(parts)
    if suffix or fragment.endswith('('):
        tail = r'\s*\('
    elif fragment[-1:].isalnum() or fragment[-1:] == '_':
        tail = r'(?!\w)'
    else:
        tail = ''
    if fragment.startswith('.'):
        return re.compile(separator + body + tail)
    return re.compile(r'(?<!\w)' + body + tail)


def _find_forbidden_fragment(code_text: str) -> Optional[tuple[str, str]]:
    """Return the first forbidden ``(fragment, advice)`` found in ``code_text``."""
    for fragment, advice in _FORBIDDEN_CODE_FRAGMENTS:
        if _fragment_pattern(fragment).search(code_text):
            return fragment, advice
    return None


def get_objects_info_via_api(code: str) -> dict[str, Any]:
    """Run FreeCAD Python that only READS objects; return its printed output.

    Keep the code cheap: it runs synchronously in the GUI thread, so
    computationally heavy snippets freeze FreeCAD. DO NOT use heavy computations.
    Loops must not exceed 10,000 iterations.
    '.isInside', '.common(' and '.distToShape(' are forbidden fragments; they
    are too heavy.
    """
    code_text = (code or '').strip()
    if not code_text:
        return {
            'success': False,
            'error': 'The "code" argument must contain FreeCAD Python code.',
        }

    forbidden = _find_forbidden_fragment(code_text)
    if forbidden is not None:
        fragment, advice = forbidden
        return {
            'success': False,
            'error': (
                f'Forbidden code fragment "{fragment}" in the "code" argument. '
                f'{advice} Rewrite the code without "{fragment}" and call '
                'get_objects_info_via_api again.'
            ),
            'forbidden_fragment': fragment,
            'recommendation': advice,
        }

    def _impl() -> dict[str, Any]:
        import io
        from contextlib import redirect_stdout

        try:
            doc = _active_doc()
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            return {
                'success': False,
                'error': f'{type(exc).__name__}: {exc}',
            }

        before = _document_object_names(doc)
        states_before = _document_object_states(doc)
        was_modified = bool(getattr(doc, 'Modified', False))
        console_before = _console_text()
        printed = io.StringIO()
        doc.openTransaction(_GET_INFO_TRANSACTION)
        # Clear the "modified" flag so it shows whether the SCRIPT changed the
        # document; the caller's own unsaved state is restored below.
        try:
            doc.Modified = False
        except Exception:  # noqa: BLE001 - the flag is only an extra signal.
            pass
        try:
            with redirect_stdout(printed):
                exec(
                    compile(code_text, '<get_objects_info_via_api>', 'exec'),
                    _code_exec_namespace(doc),
                )
            QtGui.QApplication.processEvents()
        except Exception as exc:  # noqa: BLE001 - reported to the agent as data.
            import traceback as tb

            console_output = printed.getvalue() + _console_text()[len(console_before):]
            try:
                doc.abortTransaction()
            except Exception:  # noqa: BLE001 - nothing to roll back.
                pass
            # The rollback must not swallow the caller's own unsaved work.
            try:
                doc.Modified = was_modified
            except Exception:  # noqa: BLE001 - the flag is best effort.
                pass
            return {
                'success': False,
                'error': f'{type(exc).__name__}: {exc}',
                'traceback': tb.format_exc(),
                'console_output': console_output,
            }

        # A clean read closes its transaction with commitTransaction(), so FreeCAD
        # is left exactly as it was; a script that CREATED or EDITED anything is
        # rolled back instead, and only its printed output survives.
        console_output = printed.getvalue() + _console_text()[len(console_before):]
        after = _document_object_names(doc)
        states_after = _document_object_states(doc)
        discarded = sorted(after - before)
        removed = sorted(before - after)
        edited = sorted(
            name for name, state in states_before.items()
            if name in states_after and states_after[name] != state
        )
        try:
            touched_document = bool(getattr(doc, 'Modified', False))
        except Exception:  # noqa: BLE001 - fall back to the object comparison.
            touched_document = False
        changed = bool(discarded or removed or edited or touched_document)
        try:
            if changed:
                doc.abortTransaction()
            else:
                doc.commitTransaction()
        except Exception:  # noqa: BLE001 - nothing left to close.
            pass
        # A rollback must not swallow the caller's own unsaved work, so put the
        # flag back the way it was before this read-only call.
        try:
            if changed:
                doc.Modified = was_modified
        except Exception:  # noqa: BLE001 - the flag is best effort.
            pass
        answer: dict[str, Any] = {
            'success': True,
            'status': 'read',
            'document': doc.Name,
            'object_count': len(before),
            'console_output': console_output,
            'message': (
                f"Read '{doc.Name}'; the printed output is in console_output and "
                'no change was kept.'
            ),
        }
        if discarded:
            answer['discarded'] = discarded
        if edited:
            answer['edited'] = edited
        if removed:
            answer['removed'] = removed
        if discarded or edited or removed or touched_document:
            answer['warning'] = (
                'The script changed the document; this read-only call rolled the '
                'change back and kept only the printed output.'
            )
        return answer

    return run_on_main_thread(_impl)


def delete_objects(names: list[str]) -> dict[str, Any]:
    """Delete objects in one transaction, cascading to owned content; references keep objects."""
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


#: Construction helpers ``Import.insert`` adds around every imported part. They
#: carry "geometry" of their own — an infinite ``App::Line``/``App::Plane``, a
#: single point — so summing them into the envelope of the part yields nonsense
#: (bounds of 2e+100 mm). A STEP body is never defined by them; they only
#: position it.
_IMPORT_HELPER_TYPES: tuple[str, ...] = (
    'App::Origin',
    'App::Line',
    'App::Plane',
    'App::Point',
)


def _iter_shape_holders(
    objects: list[fc.DocumentObject],
) -> Iterator[fc.DocumentObject]:
    """Yield ``objects`` and their grouped children that carry a real shape.

    A STEP file may import as a single ``Part::Feature`` or as an ``App::Part``
    assembly holding nested bodies. Walking the ``Group`` property reaches the
    bodies, and only the LEAVES are yielded: a container's own ``Shape`` already
    contains its children, so counting both would report the volume twice. The
    importer's own construction helpers (``Origin``, planes, axes, points) are
    skipped — they are not part of the part.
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
        if getattr(obj, 'TypeId', '') in _IMPORT_HELPER_TYPES:
            continue
        if not children and hasattr(obj, 'Shape'):
            yield obj


def _import_step_into_active_doc(
    file_path: Path,
    name: str = '',
) -> dict[str, Any]:
    """Import a ready-made STEP part as is into the active document.

    ``file_path`` is an existing local STEP file (a catalog download). The
    import, the measurement and the view-state repair run on the GUI thread;
    the caller merges the returned dict into its own answer. A catalog part is
    never re-modelled.

    The import is handed over AS THE LIBRARY PRODUCED IT: no wrapper object is
    added, so ``created`` lists the imported objects and the caller links,
    positions and measures the imported object itself — never its individual
    bodies. ``bounds_mm``/``size_mm``/``volume_mm3``/``solids`` describe the
    whole import; ``name`` only names the import transaction.
    """

    def _impl() -> dict[str, Any]:
        doc = _active_doc()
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

        # An imported container may hold a body whose hidden ``Tip`` would make
        # it draw nothing, and the new branch of the construction tree may not
        # be built yet (its nodes then appear at the ROOT). Both are repaired
        # here, before the part is measured or handed to the caller.
        tips_restored = _restore_imported_view_state(new_objects)

        # The import is handed over EXACTLY as the library produced it: no
        # wrapper object is added, so the caller links, positions and measures
        # the imported object itself. The envelope is summed over the bodies the
        # import created (containers are skipped — a container's own shape is
        # already the union of its children).
        ranges: dict[str, list[float]] = {}
        volume = 0.0
        solid_count = 0
        for leaf in _iter_shape_holders(new_objects):
            shape, leaf_ranges = _placed_shape_and_ranges(leaf)
            if shape is None or leaf_ranges is None:
                continue
            try:
                leaf_volume = float(shape.Volume)
            except Exception:  # noqa: BLE001 - a shell-only shape has no volume.
                leaf_volume = 0.0
            # A body that is not a solid part (a face, a wire, a blank body) must
            # not stretch the envelope of the whole import with non-finite or
            # absurd extents — the sane bodies alone describe the part.
            extents = [leaf_ranges[axis][1] - leaf_ranges[axis][0] for axis in ('x', 'y', 'z')]
            if not math.isfinite(leaf_volume) or leaf_volume < 0.0:
                continue
            if not all(math.isfinite(value) and value < 1.0e6 for value in extents):
                continue
            for axis in ('x', 'y', 'z'):
                low, high = leaf_ranges[axis]
                current = ranges.get(axis)
                if current is None:
                    ranges[axis] = [low, high]
                else:
                    current[0] = min(current[0], low)
                    current[1] = max(current[1], high)
            volume += leaf_volume
            try:
                solid_count += len(shape.Solids)
            except Exception:  # noqa: BLE001 - a shape without solids counts as none.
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


def _step_parts_filename(part: dict[str, Any]) -> str:
    """Return the temp filename for ``part``, derived from the API name."""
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


def download_step_part_to_doc(
    query: str = '',
    part_id: str = '',
    name: str = '',
    download: bool = True,
    limit: int = 10,
    page: int = 1,
    tags: Optional[list[str]] = None,
    categories: Optional[list[str]] = None,
    families: Optional[list[str]] = None,
    standards: Optional[list[str]] = None,
    timeout: float = 30.0,
) -> dict[str, Any]:
    """Search the step.parts catalog, download ONE part and import it as one link.

    The import is used AS IS. When the STEP file names its objects with a random
    string (``Part__Feature001``, ``SOLID_2``, a hash), the imported object is
    renamed with ``modify_object`` right after the import: the new Label carries
    the catalog name plus the part type (``STS3215 servo``, ``608ZZ bearing``).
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

    def _fetch(part: dict[str, Any]) -> dict[str, Any]:
        """Download ``part`` into a fresh temp directory and verify its checksum."""
        step_url = _step_parts_download_url(part)
        # The path is ALWAYS generated: a temporary directory owned by this
        # call, so a catalog part never lands in the user's project folder.
        target_dir = Path(tempfile.mkdtemp(prefix='robotcad_step_')).resolve()
        path = target_dir / _step_parts_filename(part)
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
            'path': path,
            'info': {
                'id': part.get('id'),
                'name': part.get('name'),
                'category': part.get('category'),
                'family': part.get('family'),
                'stepUrl': step_url,
                'pageUrl': part.get('pageUrl'),
                'byteSize': len(data),
                'sha256': actual,
                'checksumVerified': expected is not None,
            },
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
        part = _get(wanted_id)
    else:
        result = _search()
        items = result.get('items') or []
        if not items:
            raise RuntimeError(
                f'No parts matched the query "{wanted_query}". Try fewer tokens '
                'or an alias of the part name before reporting it unavailable.',
            )
        part = items[0]

    fetched = _fetch(part)
    imported = _import_step_into_active_doc(fetched['path'], name)
    answer: dict[str, Any] = {
        'success': bool(imported.get('success')),
        'origin': _STEP_PARTS_ORIGIN,
        'downloaded_to': str(fetched['path']),
        **fetched['info'],
    }
    for key in (
        'document',
        'path',
        'created',
        'tips_made_visible',
        'bounds_mm',
        'size_mm',
        'volume_mm3',
        'solids',
        'transaction',
        'error',
    ):
        if key in imported:
            answer[key] = imported[key]
    return answer


#: Per-topic instruction snippets; keys are the accepted ``topic`` values. The
#: reading order is defined by ``_INSTRUCTIONS_FULL_TOPIC_ORDER``:
#: ``approach_to_work`` first, ``general_algorithm`` second (the source of truth),
#: ``best_practices`` last. Every rule is stated ONCE in the topic that owns it and
#: only referenced from elsewhere — no snippet may repeat or contradict another.
_INSTRUCTIONS_BY_TOPIC: dict[str, str] = {
    'approach_to_work': """\
## Approach to work (read FIRST)

All tools act on the **active document** and take objects by `Name` or `Label` — prefer `Label`.
Subelement paths are Name-based: build them from `Reference.prefix` of `get_objects_info([link])`.
`general_algorithm` is the source of truth; the other topics add detail. Every tool description is
ONE summary sentence; arguments, result fields and pitfalls are in [tools_descriptions]. Report in
the chat after every tool call and at every important stage (REPORTING in `general_algorithm`).

### Where the parts come from (state it in the first message)

RobotCAD is the ONLY MCP server, so every part has one of three origins, tried in this order:

1. **the objects already in the document** — reuse a suitable body or imported part;
2. **the ready-made library** — `download_step_part_to_doc` (A.1), a purchasable component used as is;
3. **`create_object` / `modify_object`** — FreeCAD Python that builds what neither provides, and
   later fixes what it built (A.4).

Say this in your FIRST message — "assembling from the objects at hand and the step.parts library;
the missing parts are modelled with `create_object`/`modify_object`" — and name the part that no
source covers before you model it. A part missing from all three is reported as a blocker; nothing
is faked with a primitive.

### Hard gates (a broken gate is a defect, never a warning)

1. **Real mechanics and an actuator** — a movable joint is a mechanism (shaft in a bearing, pin in
   clevis ears, rail + carriage, screw + nut, matched gear pair) driven by an ACTUATOR chosen for
   the demand of that joint [actuators] [step_parts] §4, on its measured seats, free over the whole
   range [joints]. The actuator sits INSIDE the housing that carries it, behind the service opening
   and its lid: the ROTOR attaches to the driven link, the STATOR (connector side) to the parent
   through its own mounting holes, both sides a DESIGNED mounting and the body BOLTED down
   [mechanical_design]. The JOINT lies in the CONTACT ZONE of the pair, never in the air and never
   buried in one body [joints].
2. **Ready-made parts first** — a purchasable component and every actuator is FOUND with
   `download_step_part_to_doc` and used as is; an ACTUATOR is chosen for the computed demand of its
   joint, never the first hit [step_parts] §4 [actuators]. A CONTROL BOARD and the CAMERA MODULE are
   found the same way, chosen from the installed actuators and sensors [electronics]. The library
   has no detailed wheels, so a wheel is modelled around its servo — but FIRST look at the chosen
   actuator with `get_snapshot`: a HUB / DIRECT-DRIVE (in-wheel) motor already carries the rim, the
   tyre and the tread, and then the motor IS the wheel and no separate wheel is modelled
   [mechanical_design]. A composite `Part` is ONE product and ONE link [step_parts] §2.
3. **Seats come from measurements** — a neighbour link reproduces the measured shaft/bore diameter,
   bolt circle, boss and face offset of a ready-made part; a seat estimated by eye does not take
   the part [step_parts].
4. **No body overlap** with the parent link over the whole joint range (6.d), and on a wheeled robot
   no wheel intersects another wheel or the hull — a `top` snapshot with all wheels plus
   `check_overlap` pair by pair on ONE SIDE, and the axles sit LOW in the chassis
   [mechanical_design].
5. **Holes, cavities, seats and fastenings** are checked twice — a targeted snapshot plus
   `measure_geometry`, and a general snapshot looking INTO the cavity — and a mismatch is fixed in
   the geometry, never by moving the link [inspection]. A MODELLED body is also compared feature by
   feature with the description it was ordered by [inspection].
6. **Assembly-ready cavities** — a housing gets a large service opening closed by a lid, ribs and
   webs get fillets [inspection]; the cavity leaves free space at the ACTUATOR CONNECTOR for its
   plug, a **technical hole** for every sensor cable, and a flat area with standoffs and screw holes
   for the CONTROL BOARDS [mechanical_design]. The boards live INSIDE that housing and the camera
   module is enclosed in a protective cover with a real lens opening [electronics].
7. **Every pair of assembled parts is MOUNTED, not merely touching** — mating face with a locating
   boss/spigot/pin, bolt pattern on the measured pitch with clearance holes and a real fastener,
   torque feature plus axial retention on a driven shaft, enough flange to carry the load.
   **Every bolt has its HOLE in both parts** and **the connection is proven on BOTH objects** —
   holes enumerated on each, matched one-to-one, axes COAXIAL in the assembled position.
   **Physically buildable**: every screw head is reachable at some stage of the assembly, and a
   head buried in a monolithic body is a defect [mechanical_design].
   Every board-carrying object is drilled for the board's own holes (coaxial), and a component
   with no hole gets a fixing seat [mechanical_design].
8. **Snapshots are the only proof** — four sides per link, targeted views per seat; an object
   missing from a picture is usually hidden [inspection].
9. **A finished build** has collisions, a material for every link, mass/inertia, a clean
   `doc_recompute()`, the two `Spreadsheet` tables, and `set_robot_visible(robot)` as the LAST step;
   the sources in `robot_parts_origins` stay hidden [create_robot].
""",
    'general_algorithm': """\
## General algorithm (source of truth)

CONVENTIONS (defined once, used everywhere):

- **Sides**: LEFT/RIGHT seen from BEHIND the part (+X forward, +Y left), never an arbitrary axis.
- **References**: `<real_link>.<inner>.<feature>.<subelement>` on a Real element only (never a robot
  link `l_...`); the inner name comes from `Reference.prefix`, never guessed (links carved from one
  body share it: all wheels → `wheel001`). Write EVERY level out — a shortened path addresses
  ANOTHER element, since a link renumbers the sub-elements of the shape it links.
- **Exact values**: gaps, offsets, radii and diameters come from `measure_geometry` in mm, never
  from bounding boxes or by eye.
- **Positioning**: only the positioning tools place a part; where it sits now is irrelevant, and a
  part is described by shape, size and interfaces, never by coordinates.
- **Parent clearance**: no part of a MOVABLE link may overlap its parent over the whole joint range.
- **Functional dimension and weight**: the size matches the purpose (wheels BELOW the chassis, a
  lens OUTSIDE the body, a free lidar plane, a foot on the ground, gripper reach) and the link is a
  weight-optimised PART, never a bare primitive.
- **Nothing is accepted from a tool result alone**: snapshots prove the looks, `measure_geometry`
  the sizes, `doc_recompute()` the health.

REPORTING (mandatory, after EVERY tool call and at every important stage):

- One short chat note per call, built from what the tool returned: the object and label created, the
  value measured, the placement, the verdict fields (`success`, `status`, `overlap`, `kept`,
  `not_found`, `warnings`).
- An error is quoted with what will be fixed or retried — never swallowed or silently retried.
- Every important stage gets one too: provenance announced, plan accepted, part found, link
  positioned, gate passed or failed, source hidden again — the chat is the build log.

FINAL REPORT (mandatory, once the robot is finished — the tables are FreeCAD `Spreadsheet` objects
and the chat prints only their condensed digest):

- **Build the tables.** ONE `create_object` call after `calculate_mass_and_inertia` and the clean
  `doc_recompute()` (13a) creates and fills both sheets; a BOM built from older figures is a defect.
  `sheet = doc.addObject('Spreadsheet::Sheet', 'BOM_Master')`, the second `Power_Budget`.
  `sheet.set(cell, value)` takes **two strings** — `sheet.set('G7', str(qty))` works,
  `sheet.set('G7', qty)` raises `set() argument 2 must be str, not int`; a formula is a string
  starting with `=` (`sheet.set('G30', '=sum(G2:G29)')`, read back with `sheet.get('G30')`); a
  numeric-looking string is stored as a NUMBER, so write an SKU such as `065` as text deliberately.
  `setStyle`, `setBackground` and `mergeCells` take RANGE strings; `setColumnWidth('A', 10)` sizes
  columns — set EVERY column to TWICE the default width (`setColumnWidth(col, 2 * <default>)`), so
  the cells are readable. `exportFile(path)` writes **tab-separated** text: export `.tsv`, then confirm the file
  exists, is non-empty and holds as many rows as `sheet.getUsedRange()`. A table living only in the
  chat, or an empty sheet, is an incomplete report.
- **`BOM_Master` — exactly 10 columns A–J, one row per UNIQUE component.** Header `A1:J1` = `#`,
  `Category`, `Name`, `Model / Variant`, `SKU / Part Number`, `Manufacturer`, `Qty`, `Price / unit`,
  `Price / lot`, `Notes`. `Price / unit` is the price of ONE piece and `Price / lot` the price of the
  whole quantity of that row (`Qty` × `Price / unit`), both in USD; the last row of the `Price / lot`
  column is the GRAND TOTAL (`=sum` over that column). Prices are APPROXIMATE — say so in a `NOTE`
  row under the table (with the currency and the date of the estimate) and NEVER put a `~` next to a
  price.
  Column B carries one of SEVEN categories: `ELEC_MOD` (modules, controllers, SBCs, drivers),
  `SENSOR` (cameras, lidars, IMUs, receivers), `ACTUATOR` (servos, motors, gearboxes), `POWER`
  (batteries, BMS, regulators, converters, fuses, switches), `FASTENER` (screws, nuts, standoffs,
  washers), `CABLE` (cables, adapters, connectors, heat-shrink), `MECH` (bearings, rails, brackets,
  printed structural parts). Between categories sits ONE separator row, merged `B:J`, carrying
  `══ <CATEGORY> ══`, styled, never numbered. Identical parts are MERGED into one row with the
  quantity summed. `SKU / Part Number` is copied EXACTLY as the manufacturer writes it (`SC0923`,
  `17HS4401`), never normalised or invented; an unbranded item gets `—`. `Notes` carries only what
  must not be missed — rail and voltage, interface, an I²C address conflict, a temperature limit, a
  fastener torque — plus the **connection**: the endpoint(s) it plugs into and the interface it
  speaks (protocol; connector family and pin count; `V`/`A`), so the BOM doubles as the wiring map
  [electronics]. Column A numbers the
  data rows CONTINUOUSLY across the categories; the last row is `TOTAL QTY` with `=sum` over column
  G. A missing component, one part in two rows, a category outside the seven, or a sheet without
  the total makes the report incomplete.
- **The chat report is the CONDENSED digest of `BOM_Master`, never a second table.** At most **50
  data rows** with only `#`, `Category`, `Name`, `Model / Variant` and `Qty` — `Notes`,
  `Manufacturer`, `SKU / Part Number` and both `Price` columns dropped — plus one line naming
  `BOM_Master` as the full
  table. Over 50 real components print the first 50 and «… ещё N строк — в `BOM_Master`». Never
  invent a row; the sheet is the authority.
- **`Power_Budget` — one row per consumer, units always given.** Every actuator, board, sensor,
  receiver and regulator with its `V`, `A`, `W` (regulator losses included) and assumed duty cycle,
  then three summary rows labelled in English with the industry terms: **`Total Power
  Consumption`** (total `W` and the `A` drawn from the pack), **`Total Battery Capacity`** (usable
  `Wh` = nominal `Ah` × `V` after the depth-of-discharge margin, and the continuous `A` it
  delivers), and the **`Estimated Runtime`** (usable `Wh` ÷ total `W`) written as **whole HOURS
  plus the REMAINDER in MINUTES** — the format `H h MM min` (e.g. `3 h 25 min`, `0 h 45 min`), never
  a decimal fraction of an hour and never minutes alone — checked against at least **3 h** wheeled
  and **30 min** multicopter [electronics]. A consumer left out, a row without units, a runtime
  written as a decimal hour or as bare minutes, or a runtime below the requirement is a
  power-design DEFECT — fix it with a bigger pack or a smaller draw, never by editing the number.
  Short enough to print IN FULL in the chat; the sheet mirrors it.
- **Electronics summary — every board with its PURPOSE in one short line.** What it feeds, drives,
  reads or converts, and which devices it serves ("power distribution: battery → fuses → the two
  regulators", "drive board: four STS3215 wheel servos on the serial bus"), written from the wiring
  decided in the build, never the catalog blurb; the same sentence is the `Notes` of its
  `BOM_Master` row. A board needing more than one line does not belong to the robot [electronics].
- **Excluded from mass/inertia — the printed circuit boards, named.** State that the calculation
  **excluded** the PCB links whose `Cross::Link` has `MaterialNotCalculate = True` and **list every
  excluded board by label**, with the reason in one line: a catalog board is a solid of many nested
  bodies, so the integration can run far too long [materials]. The list also goes into the sheet as
  a `NOTE` row under `TOTAL QTY`.
- The report also states, one line each, that EVERY required actuator and battery is present and
  mounted, that the board set covers voltage conversion, control, sensing and communication, and
  that **every connected pair has a decided interface and a cable or adapter behind it**
  [electronics]. The sheets are filled BEFORE this message, so sheet and digest describe the same
  robot; the digest is the FINAL chat message, after `set_robot_visible` and the last snapshots.

0. PLAN FIRST — a TODO list written before touching the document, one item per link (Phase A), one
   per Phase-A2 step and one per Phase-B step, marked "do not compress on context compaction". The
   ORDER is fixed: electronics and actuators FIRST (A2.1), then the measured housing and the other
   mechanical objects (A2.2) with NOTHING positioned, and only then the robot tree and the
   placements (A2.3, Phase B). Per link: type
   (moving/fixed), purpose, size, parent/child topology; the mating interface with the nearest
   neighbour and the MOUNTING that realises it [mechanical_design]; the joint type and, for a
   movable joint, its mechanism with travel clearance; the ACTUATOR chosen for its computed demand
   [actuators] [step_parts] §4; the origin of the part (document / step.parts / `create_object` /
   blocker); the placement reference, mirroring risk, functional dimension, lightening;
   one sensor link per sensor with its free field of view, a LIDAR on a PEDESTAL above every
   neighbour and the targeted snapshot of its parent joint; the snapshot set; for a WHEELED robot
   the wheelbase and track with wheel radius, width and AXLE HEIGHT above the hull bottom
   [mechanical_design]. It also carries the ELECTRONICS — which boards EACH function needs, each a
   real catalog part mounted INSIDE a housing, the camera module and its cover, free space at every
   actuator connector, a technical hole for every sensor cable and the BATTERY sized from the power
   budget [electronics] — with the **ELECTRONICS LAYOUT planned BEFORE the housing**
   [mechanical_design]; the WIRING — for every connected pair the interface it speaks (protocol,
   connector family and pin count at both ends, `V`/`A`), the cable or adapter that realises it, and
   the HARNESS OBJECTS with SPATIAL names in `WiringHarnesses`, never as robot links
   [electronics]; and the closing tables: `BOM_Master` with the shorter `Power_Budget`, the
   condensed digest, and the PCB links excluded from mass/inertia. A joint without a mechanism, an
   actuator picked without the numbers of its task, a size contradicting the purpose, a cavity with
   no lid, a fastener without its hole or outside `fasteners`, a mount without holes for standard
   screws, a housing drawn before its components were measured, two electronic components closer
   than 5 mm, two bodies that interpenetrate, or a link planned as a primitive is a planning error —
   fix the plan, not the assembly.

### Phase 0 — the project document

0.1. ONE project document named after the project (`create_document` /
   `set_active_document`), verified with `list_documents()`.

### Phase A — parts availability

A.1. READY-MADE PARTS FIRST — a purchasable link or ACTUATOR is SEARCHED, not invented:
   `download_step_part_to_doc("<query>", name="<label>")` downloads the best match AND imports it
   into the active document (`part_id="<id>"` for a known record). Use it AS IS, never re-model a
   catalog part; reject a primitive envelope. An imported object whose name is a random string is
   RENAMED with `modify_object` to the catalog name plus its type (`STS3215 servo`, `608ZZ
   bearing`) [step_parts] §1. A composite import installs as exactly ONE link
   [step_parts] §2. Only an ANSWERED search (`items: []`) is a miss. A hit list is a set of
   CANDIDATES: an actuator is accepted only when its figures cover the demand of its joint
   [actuators] [step_parts] §4. Wheels are never catalog parts.

A.2. ANNOUNCE the parts' provenance [approach_to_work]: document objects → step.parts library →
   `create_object`/`modify_object`. Name in the first message the link no source covers before you
   model it, and report a link none of the three can supply as a blocker.

A.3. COMPARE THE PLAN with the document (`list_scene_objects`): reuse a suitable body or imported
   part, mark the missing links. Never fake an interface with a flat face; MEASURE every ready-made
   neighbour before describing the link beside it [step_parts] §2.

A.4. MODEL ONE MISSING LINK AT A TIME with `create_object` — one call, one link, finished first:
   a. Make the PROJECT document active and verify with `list_documents()`.
   b. Write the FreeCAD Python for ONE link: purpose, type, plan dimensions, the interfaces for the
      nearest neighbour with the MEASURED values of a ready-made one, the mechanism of a movable
      joint with travel clearance, the actuator envelope and every bore/hole/pocket that receives
      it, the service opening and lid of a housing, the technical holes for the sensor cables, the
      flat area with standoffs and screw holes for the control boards, the mount holes for STANDARD
      fasteners, rib/fillet radii, the functional dimension, the lightening [mechanical_design].
      Prescribe NO position. Build the link as SEPARATE objects ONLY where function demands it — a
      lid, a transmission element, a bolted mount/bracket/pedestal, a fastener, a purchased part, an
      electronics board: ONE `PartDesign::Body` (or `Part::Feature`) each, collected in ONE
      `Std_Part` (`App::Part`) that becomes the link; every other detail stays in its link's body —
      never fragment a plain housing into a pile of solids, never fuse a multi-part link into one
      body.
   c. READ the result: `created` (labels of what appeared), `message`, `console_output`.
   d. INSPECT IMMEDIATELY — in the very next call, before any other link — with `get_snapshot` of
      every object in `created` from `front`, `top` and `left` (the same three for `modify_object`),
      then `isometric` and, for a housing, the lid side with the lid off; COMPARE THE BODY WITH THE
      DESCRIPTION point by point [inspection].
   d2. OVERLAP CHECK OF A COMPOSITE LINK — `check_overlap(<nearby body>, <part>)` for EVERY part
      of the `Std_Part` against the NEARBY bodies (parent link, neighbours, fasteners, the actuator
      on the same seat). `overlap: true` = a defect of that part's SEATING PLACE → back to (e),
      rework the seat, not the placement [inspection].
   d3. SEATED ON A SURFACE — every part placed ON another surface is checked with
      `check_overlap` **against that surface's owner**; an intersection gets a `get_snapshot`
      of the contact before anything changes [mechanical_design].
   d4. HOUSING DESIGNED FROM MEASURED CONTENT — measure every component it must hold, fix the 3-D
      layout with at least **5 mm** between neighbours, then size the interior from that layout;
      prove every neighbour pair with `check_overlap` and a `get_snapshot` of BOTH bodies
      [mechanical_design].
   e. Mismatch → `delete_objects([<old Labels>])` and `create_object` again with the corrected
      script; correcting an existing part is `modify_object` (`create_object` aborts when the code
      adds nothing, `modify_object` when it adds an object). At most 3 attempts per link, then keep
      the part, mark it "not brought to target shape" and report it — do not stall the build.
   f. Accepted → record its Labels in the plan, next link.

### Phase A2 — electronics, actuators and the mechanical design (NO positioning)

A2.1. ELECTRONICS AND ACTUATORS FIRST — before any mechanical design and before the robot tree,
   design and add the electronics and the actuators from the available electronic components and
   actuators: every board, the battery, the camera module and every actuator of a movable joint is a
   real catalog part imported with `download_step_part_to_doc` and used as is [electronics]
   [actuators]. A board for EVERY function of the installed hardware (a regulator per rail, a driver
   per actuator bus, the host/SBC, the IMU, the receiver, the power distribution), the BATTERY sized
   from the power budget, and every connected pair with a decided interface and a real cable or
   adapter [electronics].

A2.2. MEASURE, THEN DESIGN THE HOUSING — with the ready components in the project, MEASURE every one
   of them (outline, tallest component and connector heights, mounting-hole pattern, lens barrel,
   actuator envelope and its EXTERNAL fastening holes) and design the housing around that measured
   layout, with the seats and fastenings of the required dimensions: standoffs coaxial with the
   board's own holes, response holes coaxial with the actuator's own holes, a fixing seat for a
   component with no hole, a removable lid on standard screws, at least 5 mm between neighbours
   [mechanical_design]. **Do NOT position anything at this stage** — no link, no joint and no
   placement is set here; the parts are only modelled and measured.

A2.3. THEN THE ROBOT — once the ready components and the necessary mechanical objects are designed,
   proceed to the robot design and the positioning of the parts in space: the link tree, the joints
   in their contact zones and the placements [robot_design] [positioning] (Phase B below).

### Phase B — main algorithm

1. One active project document, all other documents closed.
2. `create_robot(name)`.
3. `create_links_filled(robot, object_labels)` — ONE entry per product [step_parts] §2. Sources are
   hidden and parked in `robot_parts_origins`; confirm with `get_objects_info` that they report
   `visibility: false`, and re-hide with `change_visibility([<originals>], visible=False)` anything
   you made visible (a snapshot is not such a case) [create_robot]. From here on the robot is
   positioned through its LINKS and JOINTS only — a link is a reference with its own placement,
   the source is just the geometry sample and is never moved [robot_design].
4. Joints: two neighbouring links at a time, root link first. Every joint sits MANDATORILY in the
   CONTACT ZONE of its two links — the mating interface they really share, never in the air and
   never buried in one body [joints]. The tree is CUMULATIVE, so the PARENT JOINT is set into its
   position and orientation FIRST and the link body is oriented only afterwards, working from the
   root downwards — a joint corrected later drags its whole subtree [robot_design] [positioning].
5. `set_placement_vision_mode(robot)` — Real only.
6. Per child along the chain, ALL of a–l mandatory:
   a. POSITION: `set_placement_between(target, ref1, ref2)`, one reference on the parent and one on
      the child, both from `Geometry` of `get_objects_info`, never by index [positioning]; the pair
      is the CONTACT ZONE of the two links [joints].
   b. ORIENT THE JOINT: `rotate_object(joint, axis, angle)` so its local Z lies along the
      child's functional axis — the LINK is never rotated or mirrored for this.
   c. CORRECT THE LINK BODY SEPARATELY — the joint `Origin` and the link `MountedPlacement` are
      independent, so after 6.a/6.b the BODY can still be turned the wrong way round. Select the
      face of the link's Real element used for the placement (the child reference of
      `set_placement_between`), then `rotate_object(<link>, axis, angle_deg)` — the body turns on
      its own seat, the joint keeps its orientation, no placement is repeated. MIRROR the LINK the
      same way, only when the body penetrates the parent through its whole height:
      `rotate_object(link, 'x', 180)` (X, never Z) [positioning].
   d. OVERLAP CHECK — hard gate after orienting and after every later rotation, before
      collisions/materials: `check_overlap` against the PARENT link. Never batch, never assume
      symmetry; on failure mirror (c), re-position and re-check.
   e. ACTUATOR CHECK — a movable child has an actuator chosen for the demand of THIS joint
      [actuators], mounted on its measured seats with its fasteners on the neighbouring link,
      a transmission where the shaft does not reach, free over the whole range [joints]
      [mechanical_design]. The carrying link has a SEAT and the housing's RESPONSE holes, one per
      actuator hole, coaxial with its own in the assembled position; every separate part of a
      housing is drilled on BOTH adjacent parts [mechanical_design].
   f. SEAT ALIGNMENT — a targeted snapshot of the seat plus `measure_geometry`; the coaxiality
      verdict is in [step_parts] §3.
   g. INSTALLATION SNAPSHOTS — `isometric`, `top`, `front`, one `side` [inspection].
   h. FUNCTIONAL DIMENSION and WEIGHT check from the same snapshots and `measure_geometry`; fix the
      attachment point first, the geometry with `modify_object`.
   i. WHEELS — AXES: the rule and its check are in [joints]. CLEARANCE and AXLE HEIGHT: the
      wheel-set rules are in [mechanical_design]; prove them on the `top` and `side` snapshots with
      `measure_geometry`. BEFORE a wheel is modelled, inspect the chosen actuator with
      `get_snapshot`: a HUB / DIRECT-DRIVE motor already carries the rim, tyre and tread, so the
      motor IS the wheel and no separate wheel is modelled [mechanical_design].
   j. HOLE / CAVITY / SEAT CHECK — hard gate for the transmission and every mount: the two
      mandatory captures and the verdicts are in [inspection].
   k. ASSEMBLY ACCESS — hard gate for every HOUSING: the service opening, the lid and the rib
      fillets [inspection], plus a free approach to EVERY screw head at some stage of the build
      (no head buried in a monolithic body) [mechanical_design].
   l. SKETCH CHECK — no sketch may hang OUTSIDE the body of any object you generate
      [inspection].
7. Sensors — MANDATORY [sensors]: what the user asked, else those already in the source objects,
   else the default set. HARD GATE: no sensor may block another one's view, and a 360° lidar stays
   clear in every direction. A LIDAR sits on a modelled PEDESTAL built FIRST that lifts its scan
   plane above every neighbour, the lidar link on top, its cable down through the pedestal's
   technical hole; that parent joint is ALWAYS photographed with a targeted `get_snapshot` after
   installation and after every correction [sensors].
   A SENSOR LINK ALWAYS GETS ITS SENSOR — `create_sensor` of the matching type; a sensor link with
   no sensor is unfinished. The parent joint of the sensor link IS the sensor's orientation and the
   point it looks FROM, so it is placed and aimed accordingly — camera and lidar differently
   [sensors]. That parent joint sits STRICTLY on the camera LENS or the lidar SCANNING ORGAN, never
   on the housing, bracket or pedestal top [robot_design].
8. ELECTRONICS — the boards, the battery, the wiring and the camera module [electronics].
   A board for EVERY function of the installed hardware (a regulator per rail, a driver per
   actuator bus, the host/SBC, the IMU, the receiver, the power distribution), each a ready-made
   catalog part; the BATTERY sized from the power budget; every connected pair with a decided
   interface and a real cable or adapter.
   HARD GATE: every board and the battery INSIDE a housing on standoffs whose holes are COAXIAL
   with the board's own hole pattern (one per board hole; a part with no hole gets a fixing
   seat), behind a service opening or a lid, with plug clearance and a cable passage; the camera
   a ready-made MODULE in a cover that sees through — an opening or a transparent lid on the
   measured optical axis, with nothing OPAQUE between the lens and its target `get_snapshot` along
   that axis.
   LAYOUT BEFORE HOUSING, at least **5 mm** between neighbours, decks as separate objects on
   standard screws, every neighbour pair proven with `check_overlap` plus a `get_snapshot` of BOTH
   bodies [mechanical_design]. All screws, nuts, standoffs and inserts into the top-level
   `fasteners` folder [mechanical_design]. THEN THE HARNESS: the top-level `WiringHarnesses` group
   holds EVERY modelled cable, adapter lead and connector body — never a robot link or joint —
   each end plugged into the real connector, routed with straight runs and 90° (two 45°) or 45°
   segments, named from the SPATIAL position of its device and COLOUR-CODED by what it carries
   (one colour per function, the same everywhere) [electronics]. `set_robot_visible`
   keeps both folders visible with the robot [positioning]. PCB LINKS: `MaterialNotCalculate =
   True` on the `Cross::Link` of every board BEFORE the mass calculation, and the excluded boards
   recorded for the final report [materials].
9. Controllers and broadcasters from the purpose and the ACTUATED joints [controllers].
10. Collisions: ONE `create_collisions([...])` call without `type` [collisions].
11. `set_material([...])` for ALL the links in ONE call — a card (default `ABS-Generic`) or
    only a `density` [materials].
12. `calculate_mass_and_inertia(robot)` [materials] — with the PCB links already excluded.
12a. FOLDERS — before the tables and the visibility call: every screw, nut, washer, standoff and
    insert inside the top-level `fasteners` group, and any object downloaded or created but NOT
    used by the robot inside the top-level `tmp` group (empty a stale `tmp` with `delete_objects`)
    [mechanical_design] [create_robot].
13. `doc_recompute()` — recompute WITHOUT console errors; fix or recreate a broken object.
13a. THE TABLES — ONE `create_object` call creates and fills the two `Spreadsheet` objects:
    `BOM_Master` (10 columns A–J — `#`, `Category`, `Name`, `Model / Variant`, `SKU / Part Number`,
    `Manufacturer`, `Qty`, `Price / unit`, `Price / lot`, `Notes` — the seven categories with
    `══ <CATEGORY> ══` separator rows, continuous numbering, `TOTAL QTY` row, the `Price / lot`
    column totalled in its last row, a `NOTE` row stating the prices are approximate and no `~`
    next to a price, every column set to TWICE the default width) and `Power_Budget`, then
    `exportFile` the BOM and read
    a few cells back to prove the sheet is filled [general_algorithm]. Quantities are written with
    `str()`; an empty sheet, or a table living only in the chat, is not a report.
14. SOURCE VISIBILITY — a snapshot does not change it, so a source still visible here was shown
    by an explicit `change_visibility(..., True)`. Read the `Group` of
    `get_objects_info('robot_parts_origins')` and put every source back with ONE
    `change_visibility([<originals>], visible=False)`, then confirm `visibility: false`
    [create_robot]: a visible original draws a second copy OVER the assembly.
15. ROBOT VISIBILITY — `set_robot_visible(robot)` is the LAST call before reporting the robot
    finished: it shows the chains each link has switched ON, never the linked SOURCE, and hides
    the TOP-LEVEL objects outside the robot [positioning]. Links left hidden, or originals drawn
    over the robot, is a defect.
16. Verify with `list_scene_objects()`, ONE batched `get_objects_info([...])`,
    `measure_geometry(...)` and `get_snapshot(...)` [inspection]. Every object CREATED or
    MODIFIED is snapshotted in the call right after it, from `front`, `top` and `left`.
""",
    'step_parts': """\
## Ready-made parts (step.parts)

A purchasable component — servo, motor, gearbox, bearing, linear rail, screw, fastener, board,
connector — and every ACTUATOR is FOUND, not designed (A.1); only what the catalog cannot supply is
modelled with `create_object`/`modify_object` (A.4). The found part is the AUTHORITY for the links
around it: `size_mm`, bore/shaft diameter, bolt spacing, flange pattern and mounting seats are given,
never guessed from a datasheet.

**An actuator is not "any hit"** — the library supplies CANDIDATES and the figures must cover the
demand of ITS joint (§4); the first listed record, or one chosen for merely fitting, is a design
error [actuators].

**NO DETAILED WHEELS IN THE LIBRARY — BUT LOOK AT THE ACTUATOR BEFORE MODELLING ONE.** A "wheel"
record is at best a primitive disc without rim, hub, bolt holes or tread. Search the library for the
wheel's SERVO/MOTOR (its shaft diameter and bolt pattern define the interface) and then **inspect
that actuator with `get_snapshot`** (`isometric`, `front`, `side`) plus `measure_geometry`: a **hub
motor, in-wheel motor or direct-drive wheel actuator** already carries the rim, the tyre and the
**tread pattern**, so the motor IS the wheel and NO separate wheel is modelled — a wheel on top of
it doubles the mass and hides the real tread. This is common on **direct-drive** drives, where the
rotor is the wheel itself. Only a bare servo / gearmotor with a plain output shaft gets a wheel
MODELLED with `create_object`: tyre with tread, rim, hub with the axle bore and the bolt pattern,
weight-optimised spokes [mechanical_design].

### 1. Search and download — `download_step_part_to_doc`

ONE tool, no shell, no path argument; make the PROJECT document active first (the import is one
transaction, so a failure leaves nothing behind):

- `("<query>", name="<label>")` — search, download the best match into an auto-generated temp
  directory AND import it into the **active** document. "Best match" is an API ranking, not an
  engineering verdict: compare candidates first (`download=False`) (§4);
- `part_id="<id>"` — a known record; `download=False` — SEARCH ONLY (`limit`/`page`), returning
  `items`/`total`/`facets` without touching the document.
- Query tokens are **ANDed**, facet values ORed within a facet (`categories`, `families`,
  `standards`, `tags`). Start specific but not overconstrained (`M3 SHCS 12`) and choose by
  `attributes` (`thread`, `lengthMm`, `bore1Mm`, ...), not by name.
- A miss counts ONLY when the API answered (`items: []`); a network failure is inconclusive, so
  retry. Named actuators need alias retries (`STS3215` / `ST3215` / `3215` / `families=["feetech"]`).
- **Quality gate**: a record may be only a primitive envelope. Inspect it after import; if it is
  not a detailed model of the real component, discard it, try another record of the same class and
  rating, and only then model the part with `create_object`.
- **Name the import readably (HARD RULE).** The STEP file often names its objects with a random
  string (`Part__Feature001`, `SOLID_2`, `Body.1`, a hash, a vendor code). An imported object whose
  name is not understandable is RENAMED with `modify_object` right after the import, before it is
  linked or measured: the new `Label` carries the **object's name taken from the catalog
  description** (`name`/`description` of the record) **and its type** — e.g.
  `STS3215 servo`, `NEMA17 stepper motor`, `608ZZ bearing`, `M3x12 SHCS screw`,
  `Raspberry Pi 4 SBC board`. The label is what the plan, the snapshots, the BOM and the report
  quote, so a random string in the tree is a defect fixed in the same call chain as the import.

### 2. Use the part as is, then measure it

Never re-model a catalog part and never move it by hand (the positioning tools place it). Whatever
the STEP file holds — one body or a whole assembly — the import keeps it EXACTLY as the library
produced it and returns it in `created`: that object is used AS A WHOLE, never its individual
bodies, faces or sub-elements, for `create_links_filled`, positioning and measuring.
`size_mm`/`volume_mm3`/`solids` measure the whole import.

**A composite import is a `Part` (`App::Part`) — ONE INDIVISIBLE PRODUCT.** A STEP file of a real
component usually arrives as a `Part` container whose `Group` holds its bodies (housing, shaft,
gears, screws). Those inner objects are PARTS OF THE PRODUCT, not of the robot:

- they are **never moved, rotated, positioned or re-parented individually** — pulling a shaft or a
  gear out destroys the product;
- `set_placement_between`, `rotate_object` and every other positioning tool are called on the
  **`Part` itself** (or on the robot link made from it), never on a child of its `Group`;
- the whole `Part` becomes **exactly ONE robot link** with `create_links_filled(robot, [<Part>])`;
  no inner body ever becomes a link, a joint partner or a collision of its own;
- measurement and subelement references read the inner objects (their `Geometry` and
  `Reference.prefix`), but reading a seat is not permission to move it.

`move_objects_to_document` and `delete_objects` treat the container with its children as one unit.

Measure the neighbour's interface (the part is the AUTHORITY) — and measure the HOLE, not only its
position: only an EXTERNAL fastening may be quoted as a seat, never an internal one
[mechanical_design]. When in doubt, look with a targeted `get_snapshot` along the hole axis: free
hole with no head → external; a head fills the bore → internal.

- `get_objects_info([<part>])` — `Geometry` of every face in GLOBAL coordinates, each listing its
  own vertices: pick the mounting face, the bore/shaft the wheel or bracket rides on and the bolt
  holes; keep their centers and `Reference.prefix`. Face and vertex `name`s are the names the
  OBJECT uses, so they go into a subelement reference unchanged [inspection].
- `measure_geometry(<ref>)` without `ref2` — `radius`/`diameter`/`center`/`axis` of the bore,
  shaft, boss or cylindrical seat.
- `measure_geometry(<ref1>, <ref2>)` — face offsets, bolt-hole pitch (`center_distance`, per-axis
  `delta`) and the clearance to the neighbour.

Write the catalog `id`, the `size_mm` and those values into the plan: the neighbouring link's script
quotes them — a bore of the measured diameter at the measured offset, holes on the measured pitch
circle, a boss matching the measured face, a pocket for the envelope and room for the cable exit. For
an ACTUATOR, measure its EXTERNAL fastening holes one by one and record them as the response-hole
pattern the carrying link must reproduce [mechanical_design]; an actuator with no external
fastening hole gets a designed clamp, collar or bracket instead.

The same measurement applies to the ELECTRONICS [electronics]: a CONTROL BOARD is a catalog part
whose mounting-hole pattern, outline, height profile and connector positions are measured into the
plan, so the housing's standoffs and screw holes fall exactly on its holes; a CAMERA is a ready-made
MODULE whose outline, mounting holes, lens barrel diameter and optical-axis direction are measured,
because the cover's opening and its coaxiality with the lens are quoted from it.

### 3. Verify the mounted seat — targeted snapshot

Once the neighbour link with its seat is installed, capture the seat with the part in it —
`get_snapshot(object_name=<link>, subelement='<real_link>.<inner>...<shape_object>.FaceN')`
(`EdgeN`/`VertexN` work too) — and confirm with `measure_geometry` that the shaft/bore, pin/hole and
bolt pattern are COAXIAL and concentric. An eccentric rim, a one-sided gap, a boss flush on one side
or a tilted mating face means the seat is shifted: rework the SEAT with `modify_object`; never move
the link or the part to hide it. For an ACTUATOR the same capture must show ITS fastening holes over
the carrying link's response holes — one hole per hole, coaxial along the bolt axis.

### 4. Choose an actuator for its task

An actuator (servo, motor, gearmotor, linear actuator) is a FUNCTIONAL part: one that fits
mechanically can still be far too weak. Decide in the plan, before the neighbour is designed
[actuators] [joints]:

1. **Duty of the joint** — torque (rotary) = load mass × lever arm + payload + moved weight
   (`calculate_mass_and_inertia` [materials]) + inertia × angular acceleration + friction; force
   (prismatic) = gravity + friction + acceleration. Write the number (Nm / N).
2. **Safety factor** — 1.5–2 on the holding figure, more for shock loads; compare with the RATED
   torque/force, never the stall figure.
3. **Speed** — rated speed at the working voltage, through the gear/belt reduction, covers the
   joint's speed; otherwise pick a GEARMOTOR or add a reduction and redo 1–2.
4. **Envelope and interfaces** — shaft/key, flange, bolt pattern and body (§2) fit the neighbour and
   the housing that carries it, behind the service opening.
5. **Supply and control** — voltage/current and the cable exit match the supply and the controller;
   the joint ends up actuated [controllers].
6. **Record** — catalog `id`, rated figures, demand, factor and one line why this candidate won.

`download=False` lists candidates with their `attributes` (§1); import only the winner, measure it
(§2) and design its seats around it. An undersized pick is a defect, and so is an oversized one that
forces the link to grow. No record covers the demand → retry with aliases/facets, then report the
numbers; never take a weaker actuator to pass the search and never model a motor by hand to avoid it
[approach_to_work] [actuators].
""",
    'actuators': """\
## Actuators

Every MOVABLE link is driven by a real actuator. Choosing it is part of the ROBOT DESIGN, not a step
after the parts exist: the actuator is selected in the plan, before the neighbouring geometry is
written, and the links are then designed AROUND it [step_parts] §4:

- **Every movable joint gets its actuator, and every chosen actuator is really in the assembly
  (HARD RULE).** The count of actuators in the finished robot equals the count of movable joints in
  the plan — no movable joint left un-driven, no actuator listed in the plan but missing from the
  document, no placeholder in its place. Each one is a real catalog part imported with
  `download_step_part_to_doc`, seated and bolted on its links [mechanical_design], present in the
  robot tree and in the bill of materials of the final report [general_algorithm]. An un-driven
  movable joint, or a joint driven by a modelled block instead of a purchased actuator, is not a
  finished robot.
- **Pick the actuator for the task of its joint** — compute the duty, apply the safety factor, check
  speed, envelope, supply and control, then record the catalog `id` and the figures [step_parts] §4.
  A servo, motor, gearmotor or linear actuator that merely fits is not a choice.
- **Provide its seats and fasteners** — the link that CARRIES the actuator gets its mounting face,
  boss or pocket, the screw pattern on the measured pitch and clearance holes; the driven link gets
  the shaft/bore, hub or output flange. Sizes come from the measured catalog part, never from a
  datasheet. The rotor side attaches to the driven link, the stator (connector side) to the parent
  through its own mounting holes [joints]. The seat ALONE does not hold the actuator: the
  neighbouring link also gets the RESPONSE holes for its own fastening holes, so the housing is
  really BOLTED down; with no usable fastening hole, design a clamp, collar or bracket around its
  measured envelope [mechanical_design].
- **Design the transmission when the actuator cannot reach** — a shaft that does not span the gap, a
  motor that sits beside the axis or a torque/speed mismatch needs gears, a belt and pulleys, a
  chain, a lead screw and nut or a coupling. Design the PAIR (module and centre distance, belt
  length and tensioner, screw lead and nut mount), give both links the matching seats and put the
  actuator where its body really fits — behind a service opening of a housing, with room for the
  cable exit.
- **Keep the drive train buildable and free** — every element inserted, axially retained and free
  over the whole joint range, bearings where a shaft turns, no element floating, no collision with
  the parent (6.d) [joints].
- **Prove it** — targeted snapshots and `measure_geometry` of the actuator seat and every
  transmission element, plus one general snapshot looking INTO the cavity [inspection].

An undersized actuator, an oversized one that forces the link to grow, an actuator without its seats
and fasteners in the neighbouring links, or a drive whose force never reaches the link is a DEFECT.
Report the numbers when the library has nothing that covers the demand — do not substitute a weaker
actuator, and do not fake an actuator with a modelled block.
""",
    'mechanical_design': """\
## Mechanical design — mounting the assembled parts to each other

A robot is an ASSEMBLY, not a pile of parts: every part — bought, downloaded or modelled — is a
SEPARATE physical object that nothing holds in place. Between any two assembled parts, above all
between an ACTUATOR and what it is mounted on and drives, there must be a DESIGNED MOUNTING in the
geometry.

**SPLIT A LINK ONLY WHERE FUNCTION DEMANDS IT.** A link is ONE functional body, not a pile of
solids cut up for detail. A separate physical object (its own `PartDesign::Body`, one member of the
composite `Std_Part`) is modelled ONLY where the part must really be separate: a **lid, cover or
service hatch**, a **transmission element** (gear, pulley, belt, chain, lead screw and nut,
coupling, shaft), a **bolted-on mount, bracket or pedestal**, a **fastener**, a **purchased
component** and an **electronics board**. Bosses, ribs, pockets, walls, holes and chamfers belong to
the BODY of their link — dividing a plain housing into ten bodies to "show the detail" is a
modelling defect.

**EVERYTHING ATTACHED BY FASTENING HOLES OR OTHER FASTENERS IS ALWAYS ITS OWN SEPARATE BODY (HARD
RULE).** An object fixed to another by its fastening holes, screws, bolts, clamps or any other
fastener is modelled as a SEPARATE body and is NEVER united, cut or booleaned into the body it is
fastened to — the assembly is built from separate bodies, so every fastened part can be unscrewed,
swapped, ordered and counted on its own. A bracket, mount, pedestal, lid, deck, plate or any other
part joined by fasteners to its neighbour is its own `PartDesign::Body` / `Part::Feature` inside the
link's `Std_Part`; a part fused into the body it is bolted to is a DEFECT, fixed by separating the
bodies with `modify_object`.

**THE HOUSING IS DISASSEMBLABLE — AT LEAST TWO SEPARATE PARTS WITH COAXIAL FASTENING HOLES (HARD
RULE).** A body that encloses anything — boards, a battery, an actuator, a gearbox, a sensor, a
camera — is never a closed one-piece shell: it comes apart into at least **TWO parts** (a base /
body and a lid, cover, hatch or side panel) so the interior is reachable with the robot assembled.
The parts of the housing are SEPARATE bodies of the link — each its own `PartDesign::Body` /
`Part::Feature` inside the `Std_Part` — and they carry **COAXIAL fastening holes**: a clearance hole
in the part the screw crosses, a thread, pilot or insert hole in the part it takes, one per fastener
on the same measured pitch and coaxial in the assembled position, with the screw heads reachable. A
one-piece closed shell, a housing whose halves are fused into one solid, or a split with no coaxial
holes is a DEFECT fixed in the geometry with `modify_object`. Every part fastened to another is
ALWAYS a separate body (rule above).

**EVERY SEPARATE PART OF THE HOUSING IS DRILLED ON BOTH ADJACENT PARTS (HARD RULE).** Two parts of
one housing — base and lid, deck and wall, panel and frame, cover and body — are joined only when
**BOTH** of them carry the fastening holes of that joint: one hole per fastener, on the same
measured pitch, **COAXIAL in the assembled position** (clearance hole in the part the screw crosses,
thread / pilot / insert hole in the part it takes), so the two parts can really be screwed to each
other. Holes on one part only, a different count or pitch, or axes that miss each other is NOT a
fastening — a DEFECT fixed in the geometry with `modify_object`, proven with a `get_snapshot` along
the bolt axis showing the bore in both parts.

- **A ready-made component is NEVER fused into the housing or another body (HARD RULE).** A
  purchased part — actuator, servo, motor, gearbox, bearing, wheel, sensor, camera module, board,
  battery, switch, connector — stays a SEPARATE PHYSICAL OBJECT (its own body, or its own group in
  a `Std_Part`) exactly as it comes from the catalog, held by its **fastening holes seated on the
  mounting seats** designed for it: the seat locates it, the bolts — through its own external holes
  into the response holes of the seat — carry it. A boolean that unions, cuts or commons a
  purchased body with a modelled housing is FORBIDDEN: it destroys the part's identity, mass,
  material, serviceability and the very holes that fasten it. A component swallowed by the
  housing, or a "housing" modelled around it as one solid, is a DEFECT — separate the bodies and
  rebuild the seats with `modify_object` [step_parts] [create_robot].
- **Actuator → fixed object (stator / seat side).** The link that CARRIES the actuator gets a real
  interface: a flat FACE with a boss, spigot or pocket locating the actuator body, the bolt pattern
  copied from the measured catalog part (hole count, pitch, thread nominal) with clearance holes,
  and bosses or threaded inserts where the wall is thin. The reaction torque is taken by the
  interface (spigot, clamp, dowel pin), not by the screws alone, and the connector and cable exit
  stay reachable [actuators].
- **The actuator has a SEAT and is bolted down by the housing's RESPONSE holes COAXIAL with its own
  (HARD RULE).** The carrying link gives the actuator a real **seat** — a flat face with a boss,
  spigot, pocket or cradle that locates and centres the measured body — AND the housing's
  **response fastening holes**, one per fastening hole of the actuator, on the measured pitch and
  **coaxial with the actuator's own holes in the assembled position**, so the body is really
  fastened by SCREWS. A through hole on the actuator gets a clearance hole with head/nut recess
  plus a thread, pilot or insert in the mating part, the bolt path is free of every wall, rib and
  neighbour, and the head is reachable by a tool. A seat with no response holes, or response holes
  that miss the actuator's flange, is NOT a mounting — fix the geometry with `modify_object`, never
  shift the actuator. An actuator with NO fastening hole is held by a designed clamp, collar or
  bracket around its measured body — a real part with its own screws [inspection].
- **Actuator → movable object (rotor / output side).** The driven link gets the matching output:
  a bore, hub, clamp collar or output flange of the MEASURED shaft/bore diameter, COAXIAL
  with the joint axis (not merely parallel), with a key, flat, pin, press fit or clamping screw
  that transmits the torque without slipping, plus axial retention (shoulder, snap ring, screw,
  end cap). A shaft loose in an oversized hole carries no torque [joints].
- **Part → part when no actuator is involved.** Fixed joints, brackets, housings and their lids,
  sensor mounts, pedestals, bearing seats and transmission elements get the same: a
  mating face or seat, a bolt pattern on the measured pitch, a spigot or pin for location, a
  retaining feature, and enough flange, boss or wall for the load. A shared plane or touching point
  is not a fastening [joints].
- **Fasteners are real parts, and EVERY fastener lives in the `fasteners` folder (HARD RULE).** A
  screw, standoff, insert, dowel or nut is a purchasable component — found with
  `download_step_part_to_doc`, modelled only when the library has nothing — and its modelled hole
  quotes it: diameter, depth, thread and head recess, with enough material around it (edge
  distance, boss, rib). Every screw, nut, washer, standoff, insert, dowel and clamp screw is
  collected in ONE top-level `App::Group` named exactly **`fasteners`**, never loose in the
  document root and never buried in a link's body, so it can be counted, swapped and ordered
  separately. `set_robot_visible` keeps that folder and its content VISIBLE with the robot
  [positioning]. A fastener is its OWN object, NEVER added to a `Cross::Link` and never fused, cut
  or booleaned into a link's body — a screw that became part of a link's body is a DEFECT: take it
  out, keep the link's geometry, and put it back into `fasteners` [create_robot].
- **ONLY the EXTERNAL fastenings of a ready-made component are its mounting interface (HARD
  RULE).** A purchased part carries two kinds of holes, NOT interchangeable. An **external**
  fastening is the manufacturer's interface to the OUTSIDE world: a plain or threaded hole that is
  EMPTY — it takes YOUR screw — on the housing itself or on external feet, ears, flanges and
  brackets, and it holds nothing of the product together [step_parts] §2. An **internal** fastening
  runs into the product's own housing and is ALREADY OCCUPIED by one of its screws — the head is
  visible (countersunk, cap or pan) — because that screw joins the product's own lid, cover,
  gearbox, board or bearing cap to its body. An internal screw is NEVER a robot seat: not a hole to
  drill, tap, lengthen or replace, and the face carrying it is not the mounting face. Mount a
  component ONLY through fastenings intended for an EXTERNAL object; when the pattern is ambiguous
  decide by MEASUREMENT and a snapshot along the hole axis — an empty hole on a face, boss or foot
  is external, a hole with a screw head in it is internal. A component with no external fastening
  is held by a clamp, collar or bracket designed around its measured envelope — never by its
  internal screws.
- **Fasten through the component's OWN free holes, and drill EVERY modelled object for its
  fasteners (HARD RULE).** A ready-made component is attached to its neighbours through its own
  ready-made fastening holes — the ones WITHOUT a bolt head in them — never through a new hole
  drilled into it, never glued, tied or left resting on a face. Each hole used is proven with a
  targeted `get_snapshot` taken ALONG the hole axis: the bore is EMPTY (external fastening) and the
  response hole in YOUR part sits coaxially under it. A bore already filled by a screw head is
  internal and is never a mounting point (rule above). The same holds the other way round: a part
  YOU modelled is not a mounting interface until its OWN fastening holes exist — every modelled
  link, bracket, pedestal, seat, deck and lid carries modelled clearance/thread holes exactly where
  it is joined to another object, so the screw crosses a real bore and enters a real thread, pilot
  or insert. A modelled object joined to another with no holes at the joint is a DEFECT fixed in the
  geometry with `modify_object`, proven the same way: a `get_snapshot` along each fastener axis
  showing the bore through the body and the matching hole in the neighbour [inspection] [step_parts].
- **Mounts are drilled for STANDARD fasteners.** Every mount, bracket, flange, pedestal top, board
  standoff and lid seat carries the holes of a **standard fastener** — M2, M2.5, M3, M4, M5, M6, M8
  as the load requires — on the standard pitch of its pattern (a 25 mm grid where free, the part's
  own spacing where fixed), with a clearance hole plus a head/nut recess in the part it crosses and
  a threaded, pilot or insert hole in the part it takes. A mount without holes for standard screws
  is not a mount.
- **EVERY board-carrying object is drilled for the BOARD'S OWN mounting holes (HARD RULE).** The
  seat, deck, standoff, tray or housing that holds a board carries one clearance or thread hole per
  mounting hole of that board, on its measured pitch and **COAXIAL** with it in the assembled
  position. A board on a seat with no hole under each of its holes is NOT mounted — fix the geometry
  with `modify_object`, never the board. An electronic component with NO mounting hole of its own
  gets a real **SEAT that fixes it** — a pocket, cradle, clamp, strap or bracket around its measured
  envelope, its own screws — never left loose on a flat face [electronics] [inspection].
- **The actuator lives INSIDE the housing and its plug fits.** It sits inside the body that carries
  it, behind the service opening and its lid, and the space at its **wire connector /
  plug** stays free: the plug needs its own depth plus the cable bend radius, so the cable can be
  plugged in and removed with the link assembled. An actuator packed into a pocket no connector
  fits into is a housing DEFECT, fixed with `modify_object`.
- **Cables from the sensors reach the main body through TECHNICAL HOLES.** Every sensor or
  peripheral outside the main housing gets a **technical hole** (or a grommet / bushing
  seat) through the wall it enters — sized for its cable and plug, drilled in the same body that
  carries the sensor seat, with a rounded or bushed edge and access to feed the plug through. A
  cable with no modelled passage, squeezed between parts, is a housing defect.
- **MEASURE THE READY-MADE COMPONENTS FIRST, PLAN THEIR 3-D LAYOUT, THEN DESIGN THE HOUSING AROUND
  THAT LAYOUT (HARD RULE).** A housing is designed FROM its content: before the first wall, every
  object inside is imported and MEASURED — boards with their outlines and
  their tallest component and connector heights, the battery, drivers, converters, IMU, connectors
  and plugs — with `measure_geometry`/`get_objects_info` giving the real `size_mm` and height above
  the board, never a datasheet guess. From those numbers the LAYOUT is planned first — where each
  component sits in X/Y, how high the stack rises in Z, which face each connector and cable exits —
  and only then is the housing modelled to enclose that plan with its walls, standoffs, openings and
  lid. An interior drawn first and then "made to fit" is a DEFECT — too small or wastefully large —
  rebuilt from the measured layout, never patched [electronics].
- **A MULTI-LAYER interior is allowed — every layer is its OWN separable object on fasteners (HARD
  RULE).** When the measured components cannot sit side by side, the interior is stacked in LAYERS
  (a deck, shelf, tray or carrier plate per level, boards and modules bolted on
  top). Each layer is a **separate physical object** — its own `PartDesign::Body` /
  `Part::Feature`, a member of the link's `Std_Part` — never a step in one fused solid, so it can be
  unscrewed, lifted out and printed on its own. Each deck sits on its own standoffs, bosses or rails
  and is held by standard screws into the level below, the screw heads stay reachable from the open
  side, the vertical spacing is measured so the parts on one deck clear the deck above by the
  clearance rule below, and every layer can be removed in the assembled-then-opened state. A stack
  whose layers are one solid, whose decks have no screws, or whose upper deck traps the lower one is
  a housing DEFECT [inspection].
- **LEAVE AT LEAST 5 mm BETWEEN ELECTRONIC COMPONENTS (HARD RULE).** Side by side or between
  decks, keep a clear gap of at least **5 mm** between the ENVELOPES of two neighbours:
  board edge to board edge, board to battery, board to the tallest component of its neighbour,
  board to the wall. Measure it with `measure_geometry` (`min_distance` between the two bodies),
  never off a picture. Below 5 mm there is no room for a screwdriver, a plug, a cable bend or a
  printed rib, and the pair is a DEFECT — spread the layout or enlarge the deck.
- **NO TWO BODIES MAY INTERPENETRATE — not even two ready-made components (HARD RULE).** An
  intersection between any two bodies is physically impossible and is a DEFECT — housing and board,
  board and battery, actuator and hull, wire and crate.
  Prove every NEIGHBOUR PAIR with `check_overlap` and read the pair on a `get_snapshot` showing BOTH
  at once (`overlap: true` = interference; touching is not an overlap); `measure_geometry` is the
  companion proof. On an intersection the fix is on the objects that are NOT ready-made: the
  modelled shoe, tray, bracket, housing or deck is adapted — fitted to the measured ready-made part
  or its INTERNAL space enlarged (a deeper pocket, a raised deck, a moved wall, a wider cut-out) —
  so the purchased part keeps its exact catalog shape. The GEOMETRY OF A READY-MADE COMPONENT IS
  NEVER CORRECTED and a ready-made part is never moved to hide an interference; only when BOTH
  bodies are modelled is either side free to change. Re-run `check_overlap` after the fix
  [inspection].
- **A BOX / HOUSING that holds boards and other internals is closed by a LID ON FASTENERS, and the
  lid is big enough to put the contents IN (HARD RULE).** Every box containing boards, a battery,
  connectors, a driver, a controller or any other object is a REAL enclosure with a **removable
  lid** — never a closed shell, never an open tray. The lid is its own separate body of the link
  (`Std_Part` member), seated on a mating land or rabbet, located by a register or a spigot, and
  held by **standard screws** into the bosses of the box, with clearance and thread holes on both
  sides and a head recess [inspection]. Its clear opening and interior volume are sized from the
  **CONTENT** — the tallest component of every board, its connectors and the plug's bend radius, the
  battery, the standoffs — measured with `measure_geometry` and read on the snapshot with the lid
  OFF. A lid that cannot pass the boards over the box walls, a lid smaller than the board it must
  cover, a lid with no screws or a box sealed shut is a DEFECT, fixed in the geometry with
  `modify_object`. The boards and the camera module belong to [electronics].
- **A SENSOR BOX THAT HOUSES A CAMERA HAS AN OPENING OR A TRANSPARENT LID FACING THE LENS (HARD
  RULE).** For a sensor of camera type the enclosure around it — the camera block, the sensor box or
  the window of the main hull — carries, on the wall opposite the lens and perpendicular to the
  measured optical axis, either a real OPENING or a TRANSPARENT lid / window (a clear cover of the
  same outline, modelled as its own body and held like any lid). The lens sees through a CLEAR path:
  no opaque object — wall, rib, bracket, opaque lid, cable, mast or another part — may cover the lens
  or cross the field of view. Prove it with a `get_snapshot` taken ALONG the optical axis from
  outside toward the lens: the lens is visible, concentric with the opening or window, the window is
  transparent, and no opaque geometry stands between the camera and the target. A closed opaque
  wall, a lid that hides the lens or a bracket over the lens is a DEFECT fixed in the geometry with
  `modify_object` — never by moving the camera [sensors] [inspection].
- **A part placed ON a surface is proven with `check_overlap` against THAT surface, and an
  intersection is diagnosed with a snapshot (HARD RULE).** Seating one link on another (a block on
  the hull, a board on its standoffs, a lid on its land, a bracket on a face, a pedestal on the
  chassis top) is never accepted because it "looks seated": run `check_overlap(<surface owner>,
  <part>)` — or `measure_geometry` of the gap — against the very surface it rests on, per part of a
  composite link [inspection]. `overlap: true` there is an interference on the seat, so
  BEFORE any change take a **snapshot of the two parts at the contact**: the usual cause is an
  **uncompensated protrusion** of the finished component — a boss, a fillet, a screw head, a
  moulded rib, a weld seam, a cast draft or a chamfer the drawing did not show — that the mating
  part was designed flat against. The **RESPONSE part is fitted to its real shape** — the
  neighbouring modelled link gets the matching recess, relief, pocket, counterbore, chamfer or
  clearance step (or its mounting face is moved by that measured amount) with `modify_object`,
  quoting the measured protrusion; the ready-made part is never corrected (rule above). Re-measure
  and re-run `check_overlap` after the fix; a seat accepted after shifting or re-placing the link is
  a hidden defect, not a pass.
- **Symmetric actuators point their connectors the SAME way (preference, below the rules above).**
  On a mirrored pair — the left and right drive servo, the two wheel motors — the wire connector /
  plug faces the **same direction**: both down, both up, or both toward the centre of the housing,
  never one up and one down. It keeps the harness symmetric, the cable lengths equal and the
  assembly readable. Where a functional rule (clearance, service access, cable bend radius)
  conflicts, the functional rule wins and the deviation is stated.
- **Wheeled robots: no wheel may touch another wheel, and the axles sit LOW in the hull (HARD
  RULE).** The tires must never intersect each other, the frame or a neighbouring link — a wheel
  cutting into its neighbour, the chassis or a fender stops the drive and is a chassis-layout
  defect, not a placement one. With ALL wheels installed, prove the wheel set with
  `get_snapshot` of the chassis from `top` (and one `isometric`) and, for the wheels on ONE SIDE,
  run `check_overlap` PAIR BY PAIR: a shared axle, a tandem pair or a close bogie is exactly where
  the interference hides, and "they look parallel" is not a check. `overlap: true` between two
  wheels, or between a wheel and the hull, is fixed in the GEOMETRY (wheelbase, wheel width, radius
  or the hull side) with `modify_object`, never by nudging a link. **The wheel AXLES sit in the
  LOWER part of the chassis**, so the greater part of the wheel radius stays BELOW the hull and
  works as ground clearance: measure the axle height above the hull bottom and the wheel radius
  with `measure_geometry`, and read the layout on the `top` and `side` snapshots — an axle at mid
  height or above spends the radius on a high, tippy body and is the same kind of defect. The
  direction of the wheel parent joints is a separate rule [joints].
- **A HUB / DIRECT-DRIVE motor IS the wheel — look at the actuator BEFORE modelling a wheel (HARD
  RULE).** Before a single sketch of a wheel is written, the chosen actuator is inspected with
  `get_snapshot` from `isometric`, `front` and `side` and measured with `measure_geometry`: a
  **hub motor, in-wheel motor or direct-drive wheel actuator** already carries the rim, the tyre and
  the **tread pattern** in its own catalog geometry, so the motor IS the wheel and a separate wheel
  is NOT modelled — modelling one on top of it doubles the mass, hides the real tread and puts a
  fake tyre over a real one. This is common on **direct-drive** drives, where the rotor is the wheel
  itself. Only when the actuator is a bare servo / gearmotor with a plain output shaft is a wheel
  modelled around it, and then the tyre, its tread and the hub are quoted from the measured shaft
  and the required radius. A wheel modelled over a hub motor, or a hub motor left without its tyre
  because "a wheel is always modelled", is a DEFECT of the mechanical design [step_parts] §4.
- **A fastener HOLDER is joined to the body it serves — a floating boss, standoff or clip holds
  nothing (HARD RULE).** Every holder that carries a fastener — a boss, standoff, threaded insert
  seat, clip, cradle, strap, nut plate or bracket for a screw, nut, insert or dowel — is part of the
  body it supports and is **connected to that body**: it grows out of the wall, floor, rib or deck
  it belongs to, or it is its own separate body bolted to it (rule above), with material continuous
  between the holder and the body over the whole load path. A boss, standoff or clip that floats in
  the air, touches the body only at a point or an edge, or is separated from it by a gap carries no
  load and cannot hold the part it was made for — the screw pulls it away instead of clamping. The
  same holds for the holders of the **housing parts, components and lids**: a lid seat, a deck
  standoff, a board boss or a cover clip is joined to the body that carries it, so the fastened part
  is really supported. Prove it with `check_overlap` between the holder and its body (touching is
  not an overlap, so a real union shows as contact along a face) and a `get_snapshot` of the
  holder in place; a floating holder is a DEFECT fixed in the geometry with `modify_object`.
- **A fastener-holder post that stands NEAR a housing wall is made FLUSH against that wall (HARD
  RULE).** When a boss, standoff or post carrying a fastener stands within **1 cm** of a wall of the
  housing, it is not left as a free-standing column with a gap: it is grown **flush against the
  wall** over its whole height, so the post and the wall form one continuous piece of material. The
  post then works as a **stiffening rib of the wall** — it braces the wall against bending and
  vibration and carries the fastener load into it, instead of loading a thin wall through a small
  footprint. Measure the gap with `measure_geometry` (`min_distance` between the post and the wall)
  and prove the union with `check_overlap` (contact along a face, not an overlap) plus a
  `get_snapshot` of the post in place; a post left 1–10 mm off the wall is a DEFECT fixed in the
  geometry with `modify_object`.
- **EVERY bolt has its HOLE, on EVERY separate body, and each pair is COAXIAL in the assembly (HARD
  RULE).** A fastener is only half a mounting: every screw, standoff, insert or dowel passes
  through its OWN modelled hole in the part it crosses and holds in a modelled hole in the part it
  takes — a **clearance hole** of the fastener's nominal plus fit in the through part, a
  **counterbore or countersink** wherever the head or the nut sits flush, and a **threaded hole,
  pilot hole or insert seat** in the part that receives it. "Bolt the lid on" means the lid AND its
  counterpart each carry the holes on the same measured pitch, one hole per fastener on EACH side:
  a pair in which one object carries the holes and the other NONE, or a different COUNT or PITCH,
  is NOT a mounting — a screw with nothing to enter, a clearance hole over a solid wall. A missing
  hole is the same DEFECT as a wrong one — fix it in the geometry with `modify_object`, never in
  the placement. A hole is verified where it physically IS — on the body that owns it, never on the
  composite `Std_Part` as a whole: for every separate body take a `get_snapshot` PERPENDICULAR to
  the fastener axis (looking along the hole) plus `measure_geometry` of `radius`/`diameter` on the
  cylindrical face and `center`/`axis` on the rim; a hole missing, off the pattern, too small or
  without its head recess is a defect of THAT body. Then prove the PAIR: the two holes of one
  fastener must be **coaxial in the assembled position** — one `get_snapshot` along the same axis
  with both bodies in place shows the near hole centred inside the far one, and `check_overlap`
  proves the bodies do not interpenetrate on the seat. Two individually correct holes whose axes
  miss each other leave the bolt standing in the air: fix the seat in YOUR model
  (`modify_object`), never the placement [inspection].
- **Buildable and serviceable in the PHYSICAL world (HARD RULE).** Every fastener is reachable by a
  tool in at least ONE stage of the build and can be turned there, every part can be inserted and
  removed along a real direction without dismantling, the actuator can be swapped behind its
  service opening, and the cable routed out. Design the BUILD ORDER: a smaller block is bolted up
  first, then placed in the larger block and fastened to it. A screw head **BURIED in a monolithic
  body** — no free approach along its axis, no bore, no opening — can never be turned in reality and
  is a DEFECT fixed in the geometry, never hidden by the placement.
- **Prove it.** Measure the mating faces, bores and bolt patterns with `measure_geometry`, show the
  seat WITH the part in it in a targeted snapshot, and confirm coaxiality of shaft/bore and bolt
  pattern [step_parts] §3; `check_overlap` proves no interpenetration [inspection].
""",
    'create_robot': """\
## Creating a robot

ONE project document holds everything, named after the project. Nothing is left in a temporary
document: a part is created in the project document directly, because
`create_object`/`modify_object` always run on the ACTIVE document. The document tools
themselves are in [tools_descriptions].

Structure: `create_robot(name)` (`Cross::Robot`), `create_link(robot, name,
add_to_robot=True)` (empty `Cross::Link`), `create_links_filled(robot, object_labels)` (links
filled with Real/Visual from existing bodies).

The link tree, its two placements and the rule that a link is a REFERENCE with its own position
are in [robot_design].

**A composite library `Part` is ONE link.** Pass the `Part` itself to `create_links_filled` and
the whole product becomes exactly ONE `Cross::Link`; never pass its inner bodies — one link per
inner body splits a single manufactured component into fake robot links, and moving an inner
body breaks the product [step_parts] §2.

**The sources in `robot_parts_origins` must stay HIDDEN** — `create_links_filled` hides them
automatically (parked in the hidden `robot_parts` / `robot_parts_origins` group, so the
originals neither cover the assembly nor appear twice in a snapshot). Only an explicit
`change_visibility(..., visible=True)` on a source leaves a copy covering the real link; a
snapshot is NOT such a case — `get_snapshot` restores the visibility it found. The group is in
the `other_objects` of `list_scene_objects()`; its contents are the `Group` list of
`get_objects_info('robot_parts_origins')`. Put every source you showed back with ONE
`change_visibility([<originals>], visible=False)` and confirm `visibility: false` — a defect to
repair before the build is judged, not a cosmetic state.

**Anything downloaded or created but NOT YET USED lives in the `tmp` folder (HARD RULE).** The
project document is not a scratch pad: an object that nothing of the robot uses — a candidate
actuator that lost the comparison, a step.parts hit imported "to look at it", a test block, a
board imported but not yet placed, a shape built and then superseded — is moved into ONE
top-level `App::Group` named exactly **`tmp`** as soon as it stops being needed, never left
lying at the document root. `set_robot_visible` hides it together with the other unused objects
[positioning], so the finished picture never shows a stray part. An object that IS used by the
robot is taken OUT of `tmp`, and a stale `tmp` is emptied with `delete_objects` before the build
is reported — a document root cluttered with unused bodies, or a used part still parked in
`tmp`, is a defect of the document.
""",
    'robot_design': """\
## Robot design

A robot is a **tree** of **links** (`Cross::Link`) connected by **joints** (`Cross::Joint`):
every link except the root hangs on exactly ONE parent joint, and a joint sits between a parent
link and its child link.

**A robot is built from robot links, and a robot link is a REFERENCE to an original object with
its OWN position.** The link does not copy the geometry: it points at the source body (its
`Real` / `Visual` / `Collision` elements are `App::Link`s onto it) and carries its own placement,
and THAT placement is the 3D model of the robot. The source object keeps its own, unrelated
position and is only a **sample of the geometry** — it is never the position of a link, and it is
hidden in the 3D view (`robot_parts_origins`) so it does not cover the assembly.

**The position of a link is CUMULATIVE** — it is the product of the `Origin` of every parent
joint on the way up the tree plus the link's own `MountedPlacement`:

```
link position = Origin(parent joint) · Origin(grandparent joint) · … · MountedPlacement(link)
```

Only two placements define that tree:

- `Origin` of a joint — the transform between the joint and its **parent**;
- `MountedPlacement` of a link — the transform between the **mesh coordinates** and the link's
  origin.

Editing one value therefore moves its whole subtree, and a number that looks correct for a
straight chain is wrong for a branch of a tree.

**Position the LINKS and JOINTS of the robot, never the source objects.** When an object is part
of the robot, its place in the assembly is set on the robot's link (and on the joint that carries
it) — the source object is NOT moved, rotated or re-placed, because it holds no information about
the position of any link: it is only the geometry sample the link draws, and it ends up hidden in
the 3D view. Moving a source changes nothing in the robot and only makes the hidden original
disagree with the link.

**EVERY part of the robot MUST have its own robot link and be positioned ONLY through that link**,
because the source objects are hidden in the finished document: a part that has no link cannot be
seen, moved or exported, and a part positioned by moving its source is a defect. The ONLY
exceptions are **fasteners and wires**: they have no link in the robot structure, so their SOURCE
objects are positioned directly, in ABSOLUTE coordinates [mechanical_design] [electronics].

Because of that, **never set `Origin` or `MountedPlacement` directly**: use
`set_placement_between` and `set_placement_between_sensor_link_and_parent`. The positioning
tools compute the coordinates of the reference surfaces themselves and write the correct value
into the correct property, so the cumulative chain stays consistent. Direct property editing
(`rotate_object` included) is only for correcting an object that the positioning tools have
already placed [positioning].

**A joint is MANDATORILY in the CONTACT ZONE of its two links** — the mounting interface they
really share, so it has material on BOTH sides; a joint floating in the air or buried in one body
only is a defect. The rule, its symptoms and the fix are in [joints], and that same zone carries the
mounting holes of BOTH links [mechanical_design].

**THE PARENT JOINT IS PLACED FIRST, THE LINK BODY SECOND — HARD RULE.** The position of a link is
the product of the `Origin` of every parent joint above it and its own `MountedPlacement`, so the
parent joint of a link is the frame the link is measured in, and that joint in turn hangs on its
own parent joint (a TREE). **Always set the joint into its required position and orientation
FIRST; only after the parent joint is in place orient the link body relative to the joint frame.**
A link oriented before its joint is silently moved again when the joint is set, and a joint
corrected after its subtree was built drags the whole subtree with it. Work the tree from the root
downwards, one joint at a time. The joint of a link sits **STRICTLY at the contact point** where
that link meets its parent link — never in the air, never inside one body [positioning] [joints].

**THE PARENT JOINT OF A SENSOR SITS STRICTLY AT THE LENS OR THE SCANNING ORGAN.** The parent joint
of a sensor link is the point the sensor looks FROM, so its centre belongs exactly on the camera
**lens** or on the lidar **scanning organ** (dome / rotating head) — never on the housing, the
bracket or the pedestal top. A joint offset from the lens shifts the whole field of view and every
projection of a measurement [sensors].
""",
    'positioning': """\
## Positioning

Steps 6.a–l of the **General algorithm** are the per-child loop; this topic holds the tool
facts behind them. Placement is always done here: a part may sit anywhere, so its current
position never justifies rejecting or re-modelling it — a part is described by its shape, size
and mounting interfaces, never by coordinates.

**Never write `Origin` (joint) or `MountedPlacement` (link) directly.** The placement of a link
or a joint is CUMULATIVE — the `Origin` of every parent joint on the way up the tree multiplies
into it — so one hand-written value silently moves the whole subtree [robot_design]. The
positioning tools compute the coordinates of the reference surfaces and write the right
property themselves; `rotate_object` is a correction of an already placed object, not a
substitute for placing it.

**Position the robot's LINKS and JOINTS, never the source objects.** A link is a reference to an
original body and carries its own placement; the source keeps an unrelated position, is only the
geometry sample and is hidden in the 3D view, so moving it changes nothing in the robot
[robot_design].

**MANUAL positioning order — the parent joint FIRST, the link SECOND.** When a placement is done
by hand (setting `Origin` or `MountedPlacement` directly instead of calling a positioning tool),
the **parent joint of the link MUST be positioned first and the link itself only afterwards**:
the joint `Origin` is the frame the link's `MountedPlacement` is measured in, so a link placed
before its joint is silently moved again when the joint is set. The joint of a link MUST sit
**STRICTLY at the contact point** where that link meets its PARENT link [joints] [robot_design].
The tools `set_placement_between` and `set_placement_between_sensor_link_and_parent` do BOTH steps
at once — they place the joint and the link together — which is why they are the preferred method.

**The tree is CUMULATIVE, so the order is a DEPENDENCY, not a preference.** A link's position is
`Origin(parent joint) · Origin(grandparent joint) · … · MountedPlacement(link)`, so the parent
joint of a link depends on its own parent joint, up to the root. **Always set a joint into its
required position and orientation FIRST, and only then orient the link body relative to that joint
frame** — a joint corrected after its subtree exists moves the whole subtree, and a body oriented
before its joint is turned again by the joint. Work the tree from the root downwards, one joint at
a time [robot_design].

- `set_placement_between(target, ref1, ref2, move)` — PRIMARY method, joins a parent and a
  child reference **by their CENTERS** (face/circle = center, edge = midpoint, vertex =
  itself). One reference on the parent and one on the child, chosen from `Geometry` of
  `get_objects_info`, never by index. The reference STRING must be the full path
  `<real_link>.<inner_link_name>.<feature>.<subelement>` with every tree level written out
  (copy `Reference.prefix`/`example` from `get_objects_info`); the three failing variants and
  their shared error message are in [tools_descriptions]. `move='leaf'` (default) = the final
  chain element only. A call that moves nothing means both references hit the same point — pick
  other ones. NEVER on a camera-like (forward-looking) sensor link; a **horizontal lidar** link
  IS positioned here, then its parent joint is rotated about Z [sensors].
- `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` — the ONLY way
  for a camera / vertical-lidar link: joins the centers and turns the parent joint so the
  sensor looks along its local X (the roll about X still needs correcting) [sensors].
- `set_placement_vision_mode(robot)` — Real only; call before positioning.
- `set_robot_visible(robot, hide_other_objects)` — the FINISHED display state, the opposite end
  of the build from `set_placement_vision_mode`: it shows the chain each link has switched ON,
  hides everything else at the TOP LEVEL only, and keeps `WiringHarnesses` and `fasteners`
  visible [electronics] [mechanical_design] while `tmp` is hidden [create_robot]. Call it as the
  LAST step, after materials, collisions and `doc_recompute()`; the full argument and result
  reference is in [tools_descriptions].
- `rotate_object(object_name, axis, angle_deg)` — joint `Origin`, link `MountedPlacement` or
  LCS. Orienting a link = rotating its JOINT (its local Z is the functional axis); mirroring to
  the parent's other side = rotating the LINK 180° about X, never about Z.
- **A LINK BODY IS ROTATED SEPARATELY FROM ITS JOINT** — the two placements are independent:
  the joint carries its `Origin`, the link body its `MountedPlacement`, so a body turned the
  wrong way round (a hub facing inwards, a bracket upside down, a bore pointing away) is
  corrected with `rotate_object(<link>, axis, angle_deg)`, which turns `MountedPlacement` only
  and leaves the joint `Origin` alone. Never compensate by re-orienting the joint and never
  repeat the placement; the full procedure is step 6.c [general_algorithm].
- `measure_geometry(ref1, ref2, mode)` — millimetres: with `ref2` a distance (`distance` = real
  minimum gap, `center_distance`, per-axis `delta`), without `ref2` a radius
  (`radius`/`diameter`/`center`/`axis`). Full subelement paths or an LCS only — a bare object
  name is rejected with the expected prefix, and a path missing a level measures a different
  element.

Seats quote measured values [step_parts] §2, coaxiality is proven by a targeted snapshot
[step_parts] §3, and the wheel-axis rule belongs to the joint [joints].
""",
    'joints': """\
## Joints

A joint rotates around its **local Z** (revolute/continuous) or translates along it
(prismatic); orient that Z with `rotate_object` on the JOINT — `create_joint` has no `axis`
parameter.

**Wheel joints — HARD RULE**: the parent joint of EVERY wheel has its local Z pointing STRICTLY
LEFT relative to the chassis (its +Y, seen from behind) — one shared axle direction, never
mirrored, never a per-wheel axis. Check each wheel parent joint with
`get_snapshot('<wheel parent joint>')` (axes labelled `X`/`Y`/`Z`), fix it with
`rotate_object`, then confirm with ONE general snapshot of the chassis holding ALL wheels. The
AXIS DIRECTION is this rule; where the wheel SITS — no tire touching another tire or the hull,
and the axle low in the chassis so the radius buys ground clearance — is [mechanical_design].

**A joint sits in the CONTACT ZONE of the links it joins — HARD RULE.** Its `Origin` (centre
and local Z) lies ON the mounting interface the two links share — mating faces, bearing or
bushing seat, shaft/bore, flange, clevis ears — inside the region where their envelopes really
meet and where the mechanism's parts are modelled, so the joint has material on BOTH sides. A
joint floating in the air between two separated links, buried deep inside one body, or on a
face the other link never reaches has no material on one side — a bearing with no housing, a
pin through nothing — and is a PLACEMENT defect: place it with `set_placement_between` on the
references that actually touch, or rework a missing seat with `modify_object`; never accept it
by eye and never drag the links together to make the joint look seated. The mounting holes of
BOTH links belong in that same zone and are verified there [mechanical_design] [robot_design].

**THE PARENT JOINT IS SET FIRST, THE LINK BODY SECOND — HARD RULE.** The link position is the
cumulative product of every parent joint `Origin` and its own `MountedPlacement`, so the parent
joint is the frame the link is measured in and it hangs on its own parent joint (a TREE). Set the
joint into its required position and orientation FIRST, then orient the link body relative to that
joint frame; work from the root downwards. A joint corrected after its subtree exists moves the
whole subtree, and a body oriented before its joint is turned again by the joint [robot_design]
[positioning].

### Real mechanics (mandatory)

A joint is a MECHANISM, not two touching flat faces:

- **revolute / continuous** — shaft in a bearing/bushing, pin through clevis ears, hub on an
  axle; matching clearance, held axially;
- **prismatic** — rail + carriage, rod in a linear bushing, screw + nut; matching profile, free
  over the whole stroke;
- **fixed** — flange with a bolt pattern, boss in a socket, clamp: a real mounting surface, not
  a point;
- **gear / belt / chain** — matching module and centre distance, tensioner/idler where needed.

It must be assemblable, free over the full range and weight-optimised. Without such an
interface it is a MODELLING task (`modify_object`) — rework the part instead of accepting an
impossible joint. The mounting itself — mating face, bolt pattern, locating feature, torque
feature, axial retention, real fasteners — is [mechanical_design].

### Every movable joint needs an actuator, chosen for its task (mandatory)

- **rotary** → a servo/motor (+ gearbox where torque or speed needs it); **linear** → a lead
  screw + nut, belt, rack or a linear actuator.
- **It is picked for its task, not for being the first search hit** — the duty, safety factor,
  speed, envelope, supply and justification procedure is [step_parts] §4, the seats, fasteners
  and transmission of your own links are in [actuators].
- **Mount it on ITS seats**: envelope, shaft/bore, bolt pattern, mounting face, mass and cable
  exit come from the measured catalog part [step_parts], never from a datasheet guess.
- **Make the force REACH the link**: shaft in a hub/bore with a coupling or pinion, pulley +
  belt of the right length and centre distance, screw nut bolted to the carriage — axially
  retained, nothing slipping or floating.
- **The receiving hole/cavity** is the measured diameter, depth and offset, with clearance to
  ENTER and to move freely and a wall behind it thick enough.
- **Prove it**: targeted snapshots of the seat and of every hole/cavity plus `measure_geometry`,
  ONE general snapshot looking INTO the cavity [inspection], and no collision over the whole
  joint range (6.d).

### Tools

- `create_joint(robot, name, parent_link, child_link, type, lower, upper, effort, velocity)` —
  `type`: `fixed`/`revolute`/`prismatic`/`continuous`, limits in degrees or mm; `name` applies
  ONLY to a joint WITHOUT links; the joint belongs in the CONTACT ZONE of the two links it
  joins. For ACTIVE (movable) joints set `effort=50`, `velocity=200` unless the task says
  otherwise.
- `create_joints_filled(robot, link_labels_in_order, connect_type)` — `chain` (consecutive) or
  `spider` (all to the first); every joint it makes sits in the contact zone of its pair.
- `set_joint_values(robot, values)` — joint ROS names/Labels → degrees or mm.
""",
    'collisions': """\
## Collisions

- `create_collisions(link_or_robot, type)` — several links/robots in ONE call (never once per
  link): `link_or_robot` is a LIST, `type` one type for all or a LIST parallel to it. Default
  WITHOUT `type` (`copy` = exact geometry); primitives (`box`, `sphere`, `cylinder_x/y/z`, from
  the bounding box) ONLY on explicit request. A **robot** covers all its links, and its own
  links passed in the same call are dropped first, so nothing is duplicated.
""",
    'materials': """\
## Materials and inertia

- `set_material(object_names, material_card_path, density, card_name)` — ONE call for several
  links/robots: a `.FCMat` path or material name, or **only** `density` in kg/m^3 (no card
  needed; used directly for mass and inertia), or both (`density` overrides the card). Links
  inherit the material of the robot.
- `calculate_mass_and_inertia(robot_or_link_labels)` — mass, inertia, center of mass; a robot
  Label or a list of link Labels; needs a material AND a shape on every link.

**A printed circuit board link is EXCLUDED from the mass/inertia calculation (HARD RULE).**
Every `Cross::Link` made from a PCB — a driver, a host/SBC, an IMU, a power distribution board,
a converter, an interface board — has its `MaterialNotCalculate` property set to **`True`**,
which makes `calculate_mass_and_inertia` skip it. The reason is not accuracy, it is TIME: a
catalog board is one solid made of a great many nested bodies (every pin, pad, chip, header and
via), and a mass/inertia integration over that shape can run for a very long time and stall the
whole build. Set it with `modify_object` on the link (`link.MaterialNotCalculate = True`), right
after the board's link is created and before the final `calculate_mass_and_inertia` call, and
list the boards so excluded in the final report [general_algorithm]. A board excluded this way
contributes no mass to the robot's figure — say so plainly, and never hide the exclusion.
""",
    'controllers': """\
## Controllers and broadcasters (ros2_control)

Controller and broadcaster names MUST be `snake_case` (e.g. `diff_drive_controller`).

One controller per functional joint group, from the robot's PURPOSE and its ACTUATED joints
(`Cross::Controller` / `Cross::Broadcaster`):

- **any robot with actuated joints** → `joint_state_broadcaster` (`kind='broadcaster'`), else no
  joint states are published;
- **chassis** → `diff_drive_controller` (wheel names, separation, radius),
  `ackermann_steering_controller` or the matching omni controller; set `*_wheel_names`,
  `steering_*_names`, `base_frame_id`, `odom_frame_id`;
- **arm** → `joint_trajectory_controller`; **gripper** → `gripper_action_controller` or a
  position/trajectory controller; **other groups** (pan-tilt, lift) → a matching
  trajectory/velocity/position controller.

Measure with `measure_geometry`: **wheel separation** = nearest facing INNER faces of the right
and left wheel (not centers, not outer faces); **wheel radius** from the rim edge or cylindrical
face. LEFT/RIGHT follow the General-algorithm convention. Distance parameters are in **metres**
unless the `description` says otherwise — convert millimetres, never use a bounding box.

Flow: links/joints → functional groups → `joint_state_broadcaster` → per group
`list_controller_types` → `create_controller` → `list_controller_parameters` →
`set_controller_parameter` for `joints` / `*_wheel_names` / frames (nested parameter names
joined with `'___'`; a joint/link parameter takes a Name/Label, a list or a ROS name).

A controller runs on a real board, so the hardware behind these controllers — a driver per
actuator bus, a host board and the power distribution — is chosen in [electronics] and houses
inside the robot [mechanical_design].
""",
    'sensors': """\
## Sensors

MANDATORY (step 7). The cases are exclusive, in this order: what the user asked (type, count,
placement) → sensors already in the source objects (`Cross::Sensor`, a sensor link, a plain
camera/lidar part) → the DEFAULT SET (`rgbd_camera` looking FORWARD + a 360° `gpu_lidar` on the
chassis, plus an `rgbd_camera` on the manipulator's end link aimed at the end tool; no manipulator →
skip it, no chassis → the base link).

A `Cross::Sensor` attaches to a `Cross::Link` or a `Cross::Joint` ONLY — a `Cross::Robot` cannot
host a sensor — and has **no position of its own**: the parent joint of its element orients it.
Attach it where it BELONGS BY MEANING (camera on the head/end tool, lidar on the chassis, encoder
on the wheel joint, IMU on the base) — never the root link by default.

**One link per sensor** — the field of view is aimed through the **parent joint of the link**, so
two sensors on one link cannot be aimed independently: create a dedicated sensor link (`create_link`
+ a `fixed` joint) before `create_sensor`. Never put a sensor on a link carrying a functional part.
Exception: a joint sensor (`force_torque`) needs no link and no position.

**A SENSOR LINK ALWAYS GETS ITS SENSOR — HARD RULE.** A link created to host a sensor is finished
only with `create_sensor` of the matching type on it; a sensor link with no sensor is an unfinished
build. The **parent joint of that link IS the sensor's orientation and the point it looks FROM** and
must be placed and aimed accordingly — camera and lidar are treated differently (below).

**Nothing in front of a sensor, and no sensor in front of another — HARD RULE.** No link, bracket,
cable guide, mast or antenna may block a field of view, and one sensor looking into the BACK of
another is the same defect. Place a sensor ABOVE, BELOW, LEFT or RIGHT of the neighbour — never in
front of it and never back-to-back on the same axis: two
cameras aimed the same way are offset laterally or vertically, a camera never sits in the shadow of
a lidar dome or a mast, and a **360° lidar** needs a FREE view in ALL directions. A lens must
protrude from the body. Verify with `get_snapshot` from the direction each sensor looks and, for a
360° lidar, from `top` plus two opposite `side` views; a blocked sensor is repositioned
(`set_placement_between` / `rotate_object` on the parent joint) or reworked (`modify_object`) —
never accepted because `check_overlap` is false.

**A CAMERA'S SENSOR BOX SEES THROUGH TO THE LENS — HARD RULE.** When a camera type sensor sits
inside a box or housing (a camera block, a sensor box or the main hull), the wall OPPOSITE the lens
is not blind: it carries either a real OPENING centred on the measured optical axis, or a
TRANSPARENT lid / window of that outline (its own body, held like any lid). No OPAQUE object — wall,
rib, bracket, opaque lid, cable or mast — may cover the lens or cross its field of view. Prove it
with a `get_snapshot` taken ALONG the optical axis from outside toward the lens: the lens is visible,
concentric with the opening or window, the window is transparent, and nothing opaque stands between
the camera and its target. A closed opaque cover, a lid that hides the lens or a bracket over it is
a DEFECT fixed in the geometry with `modify_object` — never hidden by moving the camera
[mechanical_design] [electronics].

**A LIDAR SITS ON A PEDESTAL, AND THE LIDAR LINK COMES AFTER IT — HARD RULE.** A sensor link's field
of view leaves the **parent joint**, not the sensor body: that joint IS the origin of the scan zone,
so whatever surrounds it at its height limits the view, and a lidar flush on a flat face of the
parent buries the origin inside the housing, frame, raised edge or wheel tops. The build order is:

1. **the PEDESTAL first** — a real modelled mount of its own: a column, mast or boss with a
   mounting flange, **bolt holes for standard fasteners** into the parent, ribs or a draft angle
   [mechanical_design];
2. **the LIDAR LINK on top of it** — the dedicated sensor link (`create_link` + a `fixed` joint) is
   built ON the pedestal: its parent joint sits at the pedestal top, the pedestal is a separate
   object and NOT part of the sensor body, and the lidar base is screwed into the pedestal's
   modelled holes;
3. **the cable down** — a technical hole through the pedestal (and the hull) carries the lidar
   cable into the main body [mechanical_design].

The pedestal raises the **scan plane above every neighbour** — the parent's silhouette, other
sensors, masts and antennas. Design its height from the tallest obstacle around the joint
(`measure_geometry` of the joint's center against the neighbours' top faces) and keep it slim, so it
does not cut into the 360° plane either. A lidar lying directly on the body top, at the same height
as a neighbour, a sensor link whose own body is passed off as the "pedestal", or a lidar whose
parent joint sits below the hull is a DEFECT of the sensor mount: rework the pedestal with
`modify_object`, never raise the placement to fake the clearance.

**Frame check (X = look, Y = left, Z = up) — mandatory; skipping it gives a sideways image.** Read
the `X`/`Y`/`Z` labels of `get_snapshot('<joint>')` of the PARENT JOINT: +X forward (look), +Y the
frame's LEFT seen from behind, +Z up. Rotate the **parent joint** with `rotate_object`: **X** tilts
and sets Z up (the roll left after `set_placement_between_sensor_link_and_parent`), **Z** spins
(aims a forward sensor or a lidar sector), **Y** rolls (180° if the sensor looks the opposite way).
Rotations combine — re-check after each. When the SENSOR BODY alone is turned the wrong way round on
its correctly oriented joint, correct the **link** (`rotate_object(<sensor link>, ...)`, its
`MountedPlacement`, as for any other link [positioning]) — the joint frame keeps the view direction,
the body turns on its seat.

**THE PARENT JOINT SITS STRICTLY AT THE LENS OR THE SCANNING ORGAN — HARD RULE.** The parent joint
of a sensor link is the point the sensor looks FROM, so its centre belongs exactly on the camera
**lens** or on the lidar **scanning organ** (the dome / rotating head) — never on the housing, the
bracket or the pedestal top. A joint offset from the lens shifts the whole field of view and every
projection of a measurement. Place the joint on the measured lens / scanning-organ centre FIRST and
only then orient the sensor body around it [robot_design] [positioning].

**THE PARENT JOINT IS ALWAYS PHOTOGRAPHED — HARD RULE.** The frame is never accepted from reasoning
or the placement result: after the sensor link is installed AND after every correction — of the
joint or of the link body — take a **targeted snapshot of the parent joint**,
`get_snapshot(object_name='<parent joint>', isolate_object=True)`, and read its labelled axes
against +X forward, +Y LEFT, +Z up. Then re-check the view: a `front`/`side` capture from the look
direction, `top` plus two opposite `side` views for a 360° lidar. The joint snapshot is the proof,
the placement result is not.

**How the sensor sits in its working end link** — mounted into a real END LINK, never directly on a
bracket face:

- **camera** — into a LENS-type end link attached to the camera by its **BACK side** (opposite the
  optical opening), so `set_placement_between_sensor_link_and_parent` ends up looking forward. A
  lens attached by its front opening or barrel side is a defect. The camera itself is a ready-made
  catalog MODULE enclosed in a protective housing with a real lens opening [electronics].
- **lidar** — into its own end link attached by the lidar's **BOTTOM face** (the base, opposite the
  scan plane); position with `set_placement_between`, then rotate the parent joint about Z to aim
  the sector, on the pedestal described above.

**Positioning** — an existing sensor link is POSITIONED, never recreated; the tool per type is in
[positioning]. `create_sensor` builds no kinematic structure: build the dedicated link and its chain,
then `create_sensor` on it, then position, aim and check the free view.

Tools: `list_sensor_types()` (grouped by attachment), `create_sensor(element, type, name)` — on a
link or a joint only, never an existing sensor again —, and
`set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` — `sensor` is the
sensor or its sensor link; joint sensors are rejected.
""",
    'electronics': """\
## Electronics — the control boards and the camera module

A robot is DRIVEN and SENSED by electronics, so the boards are part of the design and are
CHOSEN as ready-made components, not invented: for every actuator and sensor actually installed
there is a real purchasable board that drives it or reads it [step_parts].

- **There is a board for EVERY job the robot asks for — HARD RULE.** Walk the ACTUAL actuator and
  sensor list of the plan and collect the electronics it needs, so every FUNCTION has hardware
  behind it, not merely every device: a **voltage conversion / regulation** stage for each supply
  rail (a DC-DC buck or boost converter, a BEC, a regulator module — never assumed hidden inside
  another board), **control** (the host / SBC and a driver / controller board per actuator bus and
  protocol: a serial-bus servo driver, a motor driver or ESC for DC and BLDC motors, a stepper
  driver per stepper), **sensing** (the IMU and an interface board for each sensor family that does
  not plug into the host directly), **communication** (the radio / Wi-Fi / RC receiver or telemetry
  link the robot is used through), the **power distribution** board with its battery connector,
  main switch, fuses and current/voltage monitor, and the **fasteners, standoffs, connectors and
  cable exits** each board needs. Every one is a real purchasable part chosen with
  `download_step_part_to_doc` and used AS IS — a real outline, hole pattern and connector
  positions; only a board the library cannot supply is modelled from its published drawing, and
  even then with its real outline, mounting holes and connectors, never a blank plate. A function
  with no board behind it — an unregulated rail, no receiver, a sensor with nothing to plug into —
  is an electronics DEFECT, like an actuator with no driver.
- **Check the electrical fit.** Supply voltage and current of every actuator and sensor against
  the board rating, the channel count against the number of devices, the bus and connector family
  against the device, and the power budget of the whole robot against the battery and the
  regulators — always with a margin. A board that cannot feed its devices, an actuator with no
  driver, or a battery that cannot carry the sum of the currents is the same kind of defect as a
  motor that is too weak [actuators].
- **The robot carries a real BATTERY sized for its autonomy — HARD RULE.** Power comes from a
  purchasable battery (a Li-ion / LiPo / LiFePO4 pack, a holder with cells, or the pack the robot's
  datasheet names), never an implicit "supply": it is part of the build, chosen with
  `download_step_part_to_doc`, mounted inside a housing with its own seat, strap or bracket and a
  connector to the power distribution board, with a main switch and a fuse. Its **capacity is
  derived from the power budget**, not guessed: sum the current draw of every actuator, board,
  sensor and the regulator losses at the real duty cycle, convert to watts (P = U · I), and divide
  the usable energy of the pack (Wh, after the depth-of-discharge margin, e.g. 80 % of nominal) by
  that power. The result is written in the `Power_Budget` as **whole hours plus the remainder in
  minutes** (`H h MM min`, e.g. `3 h 25 min`), never as a decimal hour. The pack must give at least
  **3 hours** of autonomous operation for a **wheeled** robot and at least **30 minutes** for a
  **multicopter**, with margin on top; a smaller pack, or a nominal capacity quoted without the
  current the actuators really draw, is a power-design DEFECT.
  A robot with a movable joint but no battery, or a battery that cannot feed the sum of the board
  and actuator currents, is not finished.
- **Every component is WIRED to the others by a NAMED connection — HARD RULE.** The design is not
  finished with the parts; the lines BETWEEN them are part of it. For every pair of connected
  electronics — board to board, board to actuator, board to sensor, board to receiver, battery to
  the power distribution board, battery to charger — the **interface** is decided and recorded: the
  **signal type and protocol** (I²C, SPI, UART, CAN, PWM/PPM, analog, USB, Ethernet), the
  **connector family and pin count** on both ends (JST-XH/GH/SH, Molex, servo header,
  XT60/XT30/T-Dean, barrel jack, screw terminal, USB-C), the **voltage and current**, the **wire
  gauge**, the **length/route**, and the **cable or adapter** as a real purchasable or modelled
  item. A connection neither end can accept — mismatched connector family, a protocol one board
  does not speak, a power lead too thin for the current — is a DEFECT fixed by choosing the
  adapter/bridge board or the right cable, never assumed away. Each such cable, adapter and
  connector goes into the bill of materials with its two endpoints [general_algorithm].
- **The wires are OBJECTS of their own in ONE `WiringHarnesses` folder, and a wire is NEVER a
  robot link (HARD RULE).** Every modelled cable, wire bundle, adapter lead and connector body that
  joins the electronics is created as its own object (a swept profile, a tube, a `Part::Feature`, a
  modelled plug) and collected in the top-level `App::DocumentObjectGroup` named exactly
  **`WiringHarnesses`**. `set_robot_visible(robot, hide_other_objects=True)` treats the folder and
  its content as an EXCEPTION and keeps them VISIBLE with the robot (the `fasteners` folder gets
  the same exception) [positioning]. A wire is NEVER put through `create_links_filled`, never
  becomes a `Cross::Link`, never gets a joint and never enters the kinematic tree: a link made from
  a cable adds a fake degree of freedom, breaks the URDF/SDF chain and shows up in collisions and
  in the mass of the wrong body.
- **Every wire is NAMED from the ACTUATOR'S REAL POSITION, not from the order it was modelled
  (HARD RULE).** A harness label states both its function and the SPATIAL place of the device it
  serves: `WH-<FUNCTION>-<POSITION>` — for a drive, `WH-DRV-<R/L><F/B>` with the **real** sides. On
  a wheeled robot **`WH-DRV-RL` must really run to the REAR LEFT actuator**; a name whose side
  disagrees with where the actuator sits is a defect fixed by renaming the object. The sides are
  the CONVENTIONS ones: LEFT/RIGHT seen from BEHIND the robot (+X forward, +Y left), FRONT/BACK
  along +X. Before naming, read each actuator's real position (its link placement,
  `get_objects_info`, or the `top` snapshot) — never assume the modelling order matches the layout.
  The same scheme covers the other harnesses (`WH-PWR-BAT`, `WH-SIG-IMU`, `WH-CAM`,
  `WH-UART-<board>`), so the folder reads as a wiring plan.
- **Every wire is COLOUR-CODED by its FUNCTION — HARD RULE.** The colour of a cable is chosen from
  what it carries, so the harness is read as a wiring plan and a fault is traced by eye without
  opening the bundle: **RED** battery positive / main power, **BLACK** ground (GND, 0 V), **YELLOW**
  +12 V rail, **ORANGE** +5 V rail, **BLUE** logic and data (I²C, SPI, UART, CAN, USB), **GREEN**
  sensor signal, **WHITE** PWM / servo control, **PURPLE** analog measurement, **BROWN** switched
  load / motor power, **GRAY** signal ground reference. The SAME function keeps the SAME colour in
  EVERY harness of the robot, one colour never carries two functions, and the colour is written in
  the object's `Label` (e.g. `WH-PWR-BAT_RED`) and in its BOM row, so model, drawing and the real
  wire agree. A harness whose power and ground leads share a colour, or a colour that contradicts
  the function, is a wiring DEFECT fixed by recolouring the object (`ViewObject.ShapeColor` in
  `modify_object`) — never accepted as cosmetic [inspection].
- **A harness is PLUGGED INTO THE MATCHING CONNECTORS, routed with straight runs and 90°/45°
  turns (HARD RULE for the ends, preference for the route).** A cable is not a line drawn between
  two boxes: its two ENDS land in the **real connectors** of the objects they join — the pin header
  or plug of a board, the wire connector of the actuator, the battery and the power distribution
  board terminals — at the measured connector position and along its mating axis, with the plug
  seated in the socket, not floating beside it, stopped short of it or crossing through the board.
  Prove each end with a targeted snapshot of the connector and `measure_geometry` of the plug
  against the socket. The ROUTE is laid for readability and real buildability: **straight runs and
  90° turns** (a 90° turn is modelled as two 45° segments) or **45° segments** where the layout
  asks — never an arbitrary free-form spline coiled across the assembly. Keep the bend radius, run
  the bundle along a wall or a rib, out of the way of moving links, and enter the housing through
  the technical hole modelled for it [mechanical_design]; a cable that cuts through a wall, a board
  or a wheel, or bends tighter than its own radius, is a harness defect fixed in the geometry with
  `modify_object`.
- **Every board lives INSIDE a housing — HARD RULE.** No board is left bare on the outside of the
  robot: each is mounted inside a real body (the main hull, a dedicated electronics box, the link
  that carries it) behind a service opening or a lid, on a flat area with mounting bosses or
  standoffs whose holes match the board's own hole pattern and are **COAXIAL** with it in the
  assembled position, with the clearance its tallest component and its connectors need, and with the
  cable passages and strain relief that reach it. A component with no mounting hole gets a real
  SEAT — a pocket, cradle, clamp, strap or bracket around its measured envelope — so it is fixed in
  place. A board screwed to the outside of a link, a board hanging in the air, a board with no hole
  under each of its holes or a standoff with no board under it is a housing defect
  [mechanical_design] [inspection].
- **The camera is a ready-made MODULE and it is COVERED — HARD RULE.** A camera is chosen from the
  catalog as a MODULE (a real PCB with its lens, its hole pattern, its flat flexible cable and its
  connector) and used as is; never a modelled box with a hole in it [step_parts]. The module is
  enclosed in a protective housing — the main body or a separate camera block — that covers it on
  every side and keeps dust, chips and knocks off the board and the flex, and that carries a real
  OPENING for the lens only — or a TRANSPARENT lid / window of the same outline — centred on the
  measured optical axis, coaxial with the lens and the module's field of view, with nothing OPAQUE
  in front of it (no wall, rib, bracket, cable or opaque cover), so the lens sees through and may
  protrude; the clear path is proven with a `get_snapshot` taken along the optical axis.
  The camera block is a real part with its own fasteners into its link, a passage for the flex
  cable, and an opening sized from the measured lens barrel [sensors] [mechanical_design]. A bare
  module, a module behind a closed wall or a cover whose opening misses the lens is a defect.
- **State what each board DOES in the finished system (HARD RULE for the report).** The
  electronics summary of the final report is not a parts list: every electronic component gets a
  **one-line statement of its role in THIS robot** — what it feeds, drives, reads or converts, and
  which devices it serves ("powers the 5 V logic rail from the 3S pack for the SBC and the IMU",
  "drives the four STS3215 bus servos of the wheels"). The purpose is written from the actual
  wiring decided in the build, never copied from the catalog blurb, and a board whose role cannot
  be stated in one line is a board the robot does not need. That same sentence is the `Notes` of
  the board's row in `BOM_Master`, with the connector it plugs into [general_algorithm].
- **Prove it** — a targeted snapshot of every board in its seat (standoffs, screw holes, plug
  clearance), one of the camera module inside its cover taken ALONG the optical axis showing the
  lens concentric with the opening or transparent window and NOTHING OPAQUE in front of it, plus
  `measure_geometry` of the board hole pitch and of the
  opening against the lens [inspection]. The harness is proven the same way: one targeted capture
  per connector end (plug seated in its socket) and one general `top` + `isometric` view of the
  assembled robot with the `WiringHarnesses` folder visible, showing every cable on its route and
  none cutting through a board, a wall or a wheel.

The mounting of a board or a camera block into its housing is a mechanical mounting like any
other — face, standoffs, standard screws, holes in both parts [mechanical_design]. A board needs
no mass and no inertia of its own: its link is excluded from the mass/inertia calculation with
`MaterialNotCalculate = True` [materials], and every excluded board is listed by label in the
report AND in a `NOTE` row under `TOTAL QTY` of `BOM_Master` [general_algorithm].
""",
    'inspection': """\
## Inspection

The arguments and result fields of the inspection tools are in [tools_descriptions]; the rules
below decide acceptance.

- `get_objects_info(object_labels)` — ONE batched call. Judge from its `Geometry` (global
  faces/vertices, `center_of_mass`, `surface_type`, `area`) and the `Reference` prefix, never from
  indices.
- `measure_geometry(...)` — exact millimetres; never estimate from bounding boxes.
- `check_overlap(parent, child)` — read `overlap`; parts merely touching are NOT an overlap.
- `get_snapshot(...)` — the ONLY verification of how a part looks.
- `delete_objects(names)` — used before re-running corrected code; `kept` means a survivor still
  references the content.
- `doc_recompute()` — after every build step, MANDATORILY after `move_objects_to_document` and
  `delete_objects`: links, joints, mass and snapshots silently work on missing geometry once a
  feature stops recomputing. An error names an object to FIX, or to DELETE and RECREATE — never
  ignored, never a reason to rebuild the robot.
- `change_visibility(...)` — a `PartDesign::Body` draws through the `Tip` of its chain, so a hidden
  `Tip` makes an object look EMPTY in the view and in every snapshot: the usual "the part is
  missing". The ORIGINAL of a robot link stays hidden on purpose (`create_links_filled` parks it in
  `robot_parts_origins`); show it only on an explicit user request and put it back to
  `visible=False` [create_robot]. A snapshot is not a visibility change to undo: it restores what
  it found.

### Snapshot verification (mandatory)

No tool result says whether a part looks right or is installed the right way round:

- **every object created or modified** — the moment its `create_object`/`modify_object` returns,
  before anything is built on it: `get_snapshot` of each label in `created` (and of the target of a
  `modify_object`) from `front`, `top` and `left`; a missing hole, a split cavity, a forgotten rib
  or a body without its lid shows there, nowhere in the result JSON;
- **a link** from at least four sides (`isometric`, `top`, `front`, one `side`);
- **an installation** the same way, per child after the overlap check: right side of the parent,
  right way round, on its interface, nothing floating;
- **symmetric parts** on BOTH sides as mirror images — a wheel hub facing outwards on one side is a
  defect even when `check_overlap` passes; fix with `rotate_object(<link>, 'x', 180)`;
- **every wheel parent joint separately** [joints], then ONE general snapshot of the chassis with
  ALL wheels — that `top`/`isometric` view also proves the WHEEL SET and the AXLE HEIGHT
  [mechanical_design];
- **the parent joint of every sensor** — a targeted capture read against +X look, +Y left, +Z up —
  after installation AND after every correction of the joint or link body [sensors]; a lidar is
  also checked on its PEDESTAL from `top` plus two opposite `side` views;
- **mechanics, not silhouette**: bosses, bolt holes, bearing seats and ribs where they belong,
  material lightened where it carries no load, tyre TREAD, gripper PAD texture. Every modelled
  fastener shows its HOLE in both joined parts — a bolt on a face with no
  clearance/counterbore/threaded hole behind it is a defect [mechanical_design]. A bare primitive
  is reworked with `modify_object`.

A snapshot always shows the FINISHED part, never a display state: the capture makes the `Tip` of
every body it draws through visible and restores it afterwards, so a part that looks half built on
an isolated capture of a robot link is a real defect. `change_visibility(..., include_tip=True)` is
for a document left with a hidden `Tip` suspected on its own, never for "repairing" a snapshot.

### Composite links: every body against its neighbours (mandatory)

A composite link is several bodies in ONE `Std_Part`, so a picture proves the whole shape but says
NOTHING about one part cutting into another body or the neighbour. Every body is therefore checked
on the MECHANICS, one call per part, with the tool — not by eye:

- for each part of the link (each object in the container's `Group`, the container included) call
  `check_overlap(<nearby body>, <part>)` against every NEARBY body: the PARENT link, the
  neighbouring links, the fasteners, the actuator sharing the seat and the other parts of the same
  link;
- `overlap: false` is what is wanted; bodies that merely TOUCH their seat are correct;
- `overlap: true` is a DEFECT OF THE SEATING PLACE of that part in YOUR model, and the part goes
  BACK FOR REWORK: `modify_object` with the corrected seat, quoting the numbers (`measure_geometry`
  on the intersecting faces; `min_distance` is 0 there when the solids intersect). Fix the seat,
  not the placement — the placement is already correct [mechanical_design].
- NEVER accepted by moving things: do not shrink or chamfer the part to fit, shift or re-place the
  link, or change the mate reference, and never take `overlap: false` after such a shift as a pass.

Run it BEFORE the link is installed and AFTER every `modify_object` of that link; the per-child
overlap gate of the installation is 6.d [general_algorithm] and does not replace this check.

### The body must match its description (mandatory)

A modelled part is a script you wrote, and a script can silently come back **without** the mounting
holes, the actuator cavities, the bolt pattern, the ribs or the lid you planned — the body still
recomputes cleanly and looks plausible. The DESCRIPTION you wrote the code from is the acceptance
list — a planned detail missing from the body is a defect like a wrong diameter. Compare POINT BY
POINT:

- **mounting holes** — present, the described COUNT, diameter, depth and pattern at the described
  offsets; a hole missing, merged or off the pattern is a defect;
- **holes on BOTH adjacent parts** — two parts of one housing (base and lid, deck and wall, panel
  and frame) each carry the holes of their joint, one per fastener, same pitch, coaxial when
  assembled; holes on one side only is a defect [mechanical_design];
- **the actuator seat and its response holes** — the seat locates the measured body AND the
  housing carries one response hole per actuator fastening hole, coaxial with it in the assembled
  position; a seat with no response holes is not a mounting [mechanical_design];
- **cavities that receive the actuator and transmission** — the envelope really is carved out
  (depth included), reachable through the service opening, sized to the measured actuator chosen
  for its joint [step_parts] §4, with free space at its CONNECTOR for the plug and cable
  [mechanical_design];
- **service and wiring features** — a technical hole for every sensor cable entering the body, and
  a flat area with standoffs and screw holes carrying the control boards [mechanical_design];
- **seats, bosses, flanges, ribs and the lid** — the features the neighbour, the joint or the
  assembly access needs, each visible in at least one snapshot;
- **every fastener holder is CONNECTED to the body it serves** — a boss, standoff, insert seat,
  clip, cradle, strap, nut plate, lid seat or deck standoff grows out of its wall, floor, rib or
  deck (or is its own body bolted to it) with material continuous over the load path; a holder
  floating in the air, touching at a point or an edge, or separated by a gap carries no load and
  is a defect [mechanical_design];
- **a fastener-holder post within 1 cm of a housing wall is FLUSH against it** — grown into the
  wall over its whole height so it acts as a stiffening rib of the wall, never left as a
  free-standing column with a 1–10 mm gap [mechanical_design];
- **the functional dimension and the lightening** — the shape responds to the purpose and is not a
  bare envelope.

How: the `front`/`top`/`left` snapshots of A.4.d (plus `isometric`), a targeted `get_snapshot` per
named feature (`subelement=<...>.FaceN`/`.EdgeN`) with `measure_geometry` for size, depth and
centre, and for a cavity the general snapshot looking INTO it; `get_objects_info` shows whether the
faces of a bolt pattern exist. A feature not visible from the current angle is re-photographed
facing it (`isolate_object=True`) — a feature nobody can see is a feature nobody verified. Missing
or misplaced → `modify_object(<corrected code>)` quoting the exact features with their numbers, or
`delete_objects([<Labels>])` + `create_object` again. Never accept it because "the solid looks
right".

### No sketch may hang outside the body (mandatory)

A sketch is a feature profile and leaves no geometry once a feature consumes it, so a flat outline
floating next to, over or through the solid means the object was built INCORRECTLY: a `Pad`/`Pocket`
did not consume it, it was never attached to a face, its support was lost after an edit, or the
profile lies beyond the material it was to cut or add. That is a DEFECT, not decoration, in every
object you produce: re-run the corrected code (`modify_object`, 3 corrections maximum) or
`delete_objects` + `create_object` so every sketch is consumed; never hide it, never accept the link
while one is visible, and re-check `doc_recompute()` — an unconsumed sketch usually comes with a
feature in an `Invalid`/`Error` state. Symptom check:
`get_snapshot(object_name=<link>, isolate_object=True)` from `isometric`/`top`/`front`/`side` plus
`get_objects_info` on the body — an outline crossing the silhouette or floating free of it.

### Transmission holes, cavities, seats and assembly access (mandatory)

Every hole, bore, slot, pocket and cavity that receives a drive element — shaft, axle, gear, pinion,
pulley, belt, coupling, bearing, lead screw, actuator — and every mounting seat and fastening is
accepted only when the element really ENTERS it and stays free. Two mandatory captures:

1. **Targeted snapshot of the hole/cavity itself** — `get_snapshot(object_name=<link>,
   subelement='<real_link>.<inner>.<feature>.<shape_object>.FaceN')` (`EdgeN` for the rim of a
   bore) plus `measure_geometry`: `radius`/`diameter` on the cylindrical face or circular edge,
   `distance` between the opening and the bottom of a blind hole, `center`/`axis` for
   concentricity. Compare with the mating size of the element and its clearance.
2. **General snapshot from the angle that looks INTO the cavity** — the targeted view proves the
   seat, the general view proves the element is really in it: nothing sticking out of the housing,
   no wall of the parent or a neighbouring feature in the path, the cavity not filled by another
   feature, no gap on one side only. The same view proves the mount is COAXIAL [step_parts] §3.

Verdicts — the PART is wrong, not the placement:

- **The element cannot be inserted** (wrong diameter, blind pocket too shallow, hole off-centre, a
  wall in the path) or a **hole/pocket is missing entirely** → rework the part with
  `modify_object` quoting the exact numbers ("the Ø6 axle does not enter the Ø5 bore", "the pocket
  is 4 mm deep and the hub is 12 mm"), or `delete_objects` and `create_object` again.
- **A seat, fastener or cavity sits in the WRONG PLACE on the general snapshot** → same verdict:
  fix the model or delete and recreate it. Never shift the link or the ready-made part to hide the
  mismatch, never shrink the element to fit.

**Assembly access** — a cavity is not a hole in the geometry, it is where a mechanism is put
together by hand in the real world. For every HOUSING take a general snapshot from the side the
**LID** opens on, with the lid removed:

- the **service opening** covers a LARGE zone and exposes the whole interior at once — the parts
  go in, are seated and fastened through it, not fished in through a slot;
- there IS a lid (a cover, the **second half of the housing**, a removable wall or panel) with
  matching screw bosses and, if it seals, a gasket/register land, built in the SAME modelling
  script as the housing;
- the snapshot after closing shows the lid seated flush, the bosses aligned, no gap and no screw
  standing in the air.

A cavity with no removable lid, one only partly reachable, a narrow slot or a blind pocket is a PART
defect however correct the bores: rework it with `modify_object` and keep the opening.

**Rib fillets** — the same snapshot shows the ribs: a radius at the rib root and at every rib-to-wall
junction, a rounded or chamfered free edge ("rib 3 mm thick, R1.5 at the root, R1 on the free
edge"). A sharp internal corner is a stress riser, cannot be moulded or machined cleanly, and is
corrected in the modelling code.
""",
    'tools_descriptions': """\
## Tools descriptions (per-tool reference)

Every tool description is ONE sentence of at most ~20 words; this section adds the arguments,
result fields and pitfalls. The RULES behind a build tool are stated ONCE, in the bracketed topic.

### Documents
- `create_document(name)` — creates AND activates; the project document is created FIRST.
- `list_documents()` — `active` names the active document; a leftover document is closed with
  `discard_changes=True`.
- `set_active_document(name)` — Name first, Label as fallback; `previous` reports the document
  active before.
- `close_document(name, discard_changes)` — with objects or unsaved changes and `discard_changes`
  false the call REFUSES and reports what would be lost; an empty document closes unguarded — move
  the parts out first.
- `move_objects_to_document(object_labels, document, source_document)` — placements are kept, a
  `PartDesign` feature moves with its `PartDesign::Body` (move `App::Part` containers or bodies,
  never a single feature), and a broken part moves with the COPY repaired. READ `success`, `health`
  and `repairs` — a repair is not an error; an object no repair saves is removed and reported in
  `errors` with `success: false`. Not needed for a `create_object` part: it already lands in the
  ACTIVE document.

### Robot, links, joints  [create_robot] [robot_design] [joints]
- `create_robot(name)` — an empty `Cross::Robot` container.
- `create_link(robot, name, add_to_robot)` — an empty `Cross::Link` (`l_...`), e.g. a dedicated
  sensor link or a link filled later.
- `create_links_filled(robot, object_labels)` — wraps existing Part/Body/App::Link objects as the
  Real/Visual of new links, in `object_labels` order; sources are moved and HIDDEN. A link is a
  REFERENCE to its source with its OWN placement — position the link, never the source
  [robot_design].
- `create_joint(robot, name, parent_link, child_link, type, lower, upper, effort, velocity)`,
  `create_joints_filled(robot, link_labels_in_order, connect_type)` and
  `set_joint_values(robot, values)` — their types, units and the `name` quirk are in [joints].

### Positioning  [positioning]

**Reference path format — the single most common cause of a failed placement call.** Both placement
tools take a face/edge/vertex of the **Real** element of a robot link, or an LCS, and the path must
name **every level**:

    <real_link>.<inner_link_name>.<feature>.<subelement>

    real_l_chassis001_.chassis001.Box.Face3                      # flat tree
    real_l_servo001_.servo002.servo_asm.mount_asm.part001.Part__Feature001.Face138
                                                                 # nested imported assembly

Take the path from `Reference{real_link, inner_link, feature, prefix, example}` of
`get_objects_info` — never write it by hand. Three variants ALWAYS fail with the same message as a
wrong selection order, since the call returns a bare `false`:

- **shortened path** — a link renumbers the subelements of the shape it links, so dropping a level
  (`real_l_..._.Face14`) silently names a DIFFERENT face;
- **path ending on a container** — `App::Part`, `App::Link` and `PartDesign::Body` group geometry
  but own no faces — descend to the shape object;
- **path hopping into the source object** — the `LinkedObject` is the original part, shared by
  every link filled from it and sitting at its own placement — the reference reads the source, not
  the link.

- `set_placement_between(target, ref1, ref2, move)` — read the returned `delta`/`alignment`;
  `ref1` is the PARENT reference, `ref2` the CHILD; `move` is `leaf` (default), `child_branch` or
  `parent_tree`.
- `set_placement_between_sensor_link_and_parent(sensor, ref_parent, ref_sensor)` — a joint sensor
  is rejected; `sensor` is the sensor object or its sensor link; `ref_parent` first, `ref_sensor`
  second.
- `rotate_object(object_name, axis, angle_deg)` — which of the three placements it turns is in
  [positioning]; on a LINK it turns only `MountedPlacement`, so the body is corrected
  independently of the joint `Origin`.
- `set_placement_vision_mode(robot)` — an empty `robot` covers all robots.
- `set_robot_visible(robot, hide_other_objects)` — an empty `robot` covers all robots; the chains
  shown are the ones each link has switched ON, `hide_other_objects` (default `true`) hides the
  TOP-LEVEL objects outside the robot without descending into their trees. The `WiringHarnesses`
  and `fasteners` folders are the EXCEPTION: both and their content stay VISIBLE even with
  `hide_other_objects=True` [electronics] [mechanical_design]; `tmp` is hidden like any other
  unused object [create_robot]. Returns `links` (`enabled` and the element `links` per level of
  detail), `shown`, `hidden`, `hidden_others`, `wiring_harnesses`, `harness_objects`, `fasteners`,
  `fastener_objects`.
- `set_object_placement` is DISABLED: `set_placement_between` is the method.

### Ready-made parts  [step_parts]
- `download_step_part_to_doc(query, part_id, name, download, limit, page, tags, categories,
  families, standards, timeout)` — the ONLY way to a catalog part. `query` tokens are ANDed
  ("M3 SHCS 12"); `part_id` fetches a known record; facets (`tags`, `categories`, `families`,
  `standards`) are ORed and repeatable; `limit` (API caps it at 500) and `page` (1-based) page the
  search; `timeout` is the HTTP timeout in seconds. There is NO path/`out_dir`/`filename`
  argument: `download` (default `true`) imports straight into the active document from an
  auto-generated temp directory, verified against the published `sha256`, keeping the part exactly
  as the library produced it; `false` returns only `items`/`total`/`facets`. Returns `created` plus
  `size_mm`, `volume_mm3` and `solids` over the whole import; `name` only names the import
  transaction (default the file stem). Use the imported object AS A WHOLE [step_parts] §2. An
  ACTUATOR is compared across `items` (`download=False`) and imported by `part_id` once
  [step_parts] §4 is decided. An imported object whose name is a random string
  (`Part__Feature001`, `SOLID_2`, a hash) is RENAMED with `modify_object` right after the import
  to the catalog name plus its type (`STS3215 servo`, `608ZZ bearing`) [step_parts] §1.

### Modelling parts with code  [actuators] [inspection]

The ONLY way a part is designed: document objects and the step.parts library are reused, and
whatever neither supplies is built by these two tools — there is no second design server.

- `create_object(code)` CREATES objects, `modify_object(code)` CHANGES existing ones. Both run the
  script unchanged in ONE transaction on the ACTIVE document. In scope: `doc`, `App`/`FreeCAD`,
  `Gui`/`FreeCADGui`, `Part`, `Sketcher`, `math`, `PartDesign` and
  `Vector`/`Rotation`/`Placement`/`Matrix`. Write it self-contained, name every object with a
  readable `Label`. A link is ONE functional body split into separate
  `PartDesign::Body`/`Part::Feature` objects ONLY where function demands it, collected in ONE
  `Std_Part` [mechanical_design]; never fragment a housing for detail, never fuse a multi-part
  link. Give it connector room, technical cable holes and board standoffs [mechanical_design].
  Success: `{success: true, status: 'executed', action, document, transaction, object_count,
  created, tips_made_visible, message, console_output}` — read `created`/`message`. Failure:
  `{success: false, error, traceback, console_output}` with the transaction rolled back — read
  `error`/`traceback`, correct and call again, then `doc_recompute()`. They are NOT
  interchangeable: `create_object` ABORTS when the code adds no object, `modify_object` when it
  adds one.
- `get_objects_info_via_api(code)` — the READ-ONLY sibling: the same FreeCAD Python to interrogate
  the API (`App.ActiveDocument`, `obj.Shape.Faces`, `Shape.exportStep`, ...) when
  `get_objects_info`/`measure_geometry` do not expose the needed fact. Everything the script
  `print`s, plus the FreeCAD console text, comes back in `console_output`; the call runs in its own
  transaction, COMMITTED when the script changed nothing and ABORTED when it did, so the document
  is never left changed (`discarded`/`edited`/`removed` list the created, modified and deleted
  objects, `warning` confirms the rollback). Returns `{success, status: 'read', document,
  object_count, console_output, message}` or `{success: false, error, traceback, console_output}`.
  Read-only: never use it to build or fix a part. Keep the code cheap — it runs synchronously in
  the GUI thread, so a heavy loop or full-shape scan freezes FreeCAD. FORBIDDEN fragments are
  rejected BEFORE the code runs: `.isInside`, `.common(` and `.distToShape(` return `{success:
  false, error, forbidden_fragment, recommendation}` and nothing is executed — rewrite the snippet
  with a cheap alternative (a direct comparison against the `obj.Shape.BoundBox` coordinates) and
  call again.
- ONE link per call, then the acceptance gate of A.4.d — the `front`/`top`/`left` snapshots of
  every label in `created` (of the target after `modify_object`) and, for a composite link,
  `check_overlap` per body against the NEARBY bodies — before the next link is built
  [inspection].
- A correction of an EXISTING part is `modify_object`; a part rebuilt from scratch is
  `delete_objects([<Labels>])` then `create_object`, at most 3 attempts per link (A.4.e). The tool
  runs your code, it does not judge the part: the acceptance list is the description compared
  point by point, and every seat, bore and cavity is photographed and measured [inspection].

### Deleting and re-creating  [inspection]
- `delete_objects(names)` — Labels preferred, Names accepted; ONE transaction. OWNED content goes
  too (a body takes its sketch, pads, dress-ups and `Origin`), because `removeObject` drops
  exactly ONE object and a child left behind would sit parentless at the tree root.
  Owned content a surviving object still references is KEPT and reported in `kept` — clear the
  reference (e.g. `Link.Real = []`) and delete again. Returns
  `{success, document, deleted, cascade, kept, not_found}`.

### Inspection and health  [inspection]
- `list_scene_objects()` — the JSON scene: the cheap first look at what exists. The hidden
  `robot_parts` / `robot_parts_origins` containers appear in `other_objects`.
- `get_objects_info(object_labels, max_internal_geometry_items)` — ALWAYS batched
  (`max_internal_geometry_items` defaults to 100, minimum 100, faces per object); an unresolvable
  name lands in `errors`, so one bad Label does not lose the rest. Each entry carries the basic
  info, `visibility`/`tip_visibility` (`null` without a tip, as on links and joints), `Group`,
  `Geometry` (faces in **global** coordinates with `center_of_mass`/`surface_type`/`area`) and a
  `Reference` block with the exact subelement `prefix`. Vertices appear ONLY inside the faces that
  use them (`Geometry.faces[].vertices`), named **as the object names them** (`Vertex60`), so every
  `name` copies straight into a subelement reference; an unconfirmed face `name` is flagged
  `name_unverified`.
- `change_visibility(object_labels, visible, include_tip)` — one call for several objects;
  `include_tip` (default `true`) also toggles each build chain's `Tip` (a hidden `Tip` draws
  nothing, so a body looks empty). Previous states in `previous_visibility` /
  `tip_previous_visibility`. Sources in `robot_parts_origins` are hidden automatically; a call that
  showed one must be undone [create_robot]. `get_snapshot` needs no undo.
- `check_overlap(parent, child, tolerance)` — read `overlap`; parts merely touching are NOT an
  overlap, and `tolerance` (mm, default 1e-6) is the touch margin. Bounding boxes that are apart
  skip the boolean, so a detailed part cannot hang the call; `min_distance` is 0 when the solids
  intersect, `duration_s` reports the cost.
- `measure_geometry(ref1, ref2, mode)` — millimetres. `ref1`/`ref2` follow the reference path
  format above, or an LCS name; a bare object name is rejected with a hint naming the expected
  prefix. With `ref2`: `distance` (real minimum gap), `center_distance`, per-axis `delta` and
  `closest_points`; without it: `radius`/`diameter`/`center`/`axis` of a circular edge or a
  cylindrical/spherical/toroidal/conical face. `mode='auto'` (default) picks by `ref2`;
  `distance`/`radius` force one.
- `get_snapshot(width, height, format, object_name, view, isolate_object, subelement, gap_mm,
  only_robot_link, highlight_object, keep_visible_objects, hide_objects)` — the 3D view as an
  image block. `object_name` (**Label** first, then Name) or a COMPLETE `subelement` path is
  REQUIRED. `view`: `isometric` (default), `axonometric`, `top`, `bottom`, `front`, `rear`,
  `left`, `right` (aliases `iso`, `axo`, `back`, `side`); one call per side — the framing is
  kept, only the viewpoint turns. A **joint** target carries labelled `X`/`Y`/`Z` axes; sensor
  FOV zones are always hidden.
  - The part is photographed FINISHED and fitted to what is ON SCREEN (the target alone, else the
    whole scene): the `Tip` of every body on the way and the visibility chain above the target are
    shown and restored (containers gate their children); intermediate features, expanded sources
    and `App::Origin`/`Plane`/`Line`/`Point` never are. A `Cross::Link` is a container, so its
    `real_...` `App::Link` is fitted.
  - `isolate_object` (default `true`) hides the unrelated objects; `false` keeps the scene AND
    shows every `Cross::Link` with its `Tip` (otherwise neighbouring links come out missing).
  - `keep_visible_objects` / `hide_objects` act for the capture only and are restored, also on
    failure; a name hides the PART, not one node — its `Tip`, `Group` subtree and the
    `LinkedObject` source of every link in that tree.
  - `highlight_object` paints the target green and half transparent (its normal drawing off);
    for a `subelement` a green fill versus a 3 px outline. Nothing is written to the document.
  - `only_robot_link` is ADDRESSING: `true` (STRICT) requires a path that starts at a link and
    stays on it (`l_wheel001.wheel001.Cylinder.Face2`); an ordinary part, a `PartDesign` feature, a
    shared source body, a Real-tree object named without its link or the `LinkedObject` itself is
    REFUSED — the picture would show the shared original at its own placement. `false` (LENIENT,
    default) captures any object; one capture never mixes the modes.
  - A `subelement` capture frames THAT feature (3 px outline) with `gap_mm` (clamped 30…500,
    default 100) scaling the view height — sub-element captures ONLY; the path must be
    COMPLETE or it resolves to a DIFFERENT face.
- `doc_recompute(document)` — read `console_errors` and `problem_objects`; either non-empty
  means repair.

### Collisions  [collisions]
- `create_collisions(link_or_robot, type)` — `link_or_robot` and `type` each take one value or a
  list parallel to the other; the default `type` is in [collisions].

### Materials, controllers, sensors  [materials] [controllers] [sensors]
- `set_material(object_names, material_card_path, density, card_name)` — `card_name` names the
  card, `material_card_path` is a `.FCMat` path or a material name; `density` precedence is in
  [materials].
- `calculate_mass_and_inertia(robot_or_link_labels)` — a robot Label or a list of link Labels;
  the requirement is in [materials].
- `list_controller_types()` — `name`, `description`, `plugin_class_name`, `parameter_count` per
  available controller and broadcaster.
- `create_controller(robot, type, kind, name)` — `type` is the ROS name
  (`joint_state_broadcaster`, `diff_drive_controller`) or the plugin class full name, `kind` is
  `controller` (default) or `broadcaster`, `name` overrides the Label;
  `get_robot_controllers(robot)` lists what the robot already has.
- `list_controller_parameters(controller)` / `set_controller_parameter(controller, parameter,
  value)` / `set_controller_parameters(controller, values)` — a full parameter name joins nested
  levels with `___`; a link/joint parameter takes a name or a list of names, a vector `[x, y, z]`,
  a placement `{x, y, z, q0..q3}` or a plain number. DISTANCES ARE IN METRES — convert the model
  measurement first.
- `list_sensor_types()` — sensors grouped by the element they attach to.
- `create_sensor(element, type, name)` — `element` is a `Cross::Link` or a `Cross::Joint`, never a
  `Cross::Robot`; `type` comes from `list_sensor_types()`; the link has to exist first [sensors].
- `instructions_to_work_with_tools(topic)` — this text; `topic='all'` returns every topic in
  reading order, otherwise that topic plus its `[linked]` ones. Pure information, it never
  modifies the document.

### Result conventions
Every tool answers with a JSON object: READ the verdict fields first (`success`, `status`,
`overlap`, `errors`, `not_found`, `kept`, `warnings`). An expected failure (wrong object type,
invalid reference, missing joint) arrives as an error message without a traceback — fix the call,
never retry blindly; `messages` carries the non-fatal warnings. After EVERY call post a short chat
note on the result and report any error text with the intended fix [general_algorithm]. The
finished robot closes with the mandatory FINAL REPORT tables [general_algorithm].
""",
    'best_practices': """\
## Best practices (read LAST)

A checklist over the rules defined above — no new rules:

- FIRST MESSAGE: where the parts come from is announced [approach_to_work].
- One TODO list from the **General algorithm**, one item at a time: project document → per-link
  items (Phase A) → electronics and actuators (A2.1) → measured housing and mechanical objects
  (A2.2, NOTHING positioned) → robot/links → joints → positioning → sensors → controllers →
  collisions/materials → tables → visibility.
- The ORDER is fixed: the electronics and the actuators are designed and added FIRST, the housing
  is then designed from their MEASURED layout, and only afterwards is the robot built and the
  parts positioned in space [general_algorithm] [electronics] [mechanical_design] [robot_design].
- ONE project document; leftovers closed with `discard_changes=True`.
- ONE link per `create_object` call, interfaces included; where it ends up is the positioning
  tools' business. A link is ONE functional body, split into several bodies of one `Std_Part`
  ONLY where function demands it, never fragmented for detail and never fused into one body
  [mechanical_design]. Everything attached by fastening holes or other fasteners is ALWAYS its own
  separate body, never united into the body it is fastened to [mechanical_design].
- Every mount is drilled for STANDARD fasteners (M2…M8, standard pitch); the actuator sits
  inside the housing with free space at its connector for the plug; every sensor cable entering
  the body has a modelled technical hole; the housing reserves a flat area with standoffs and
  holes for the CONTROL BOARDS [mechanical_design].
- A ready-made part is fastened through its OWN free holes (no bolt head in them), a modelled part
  carries its OWN holes at every joint, and both are proven with a `get_snapshot` along the bolt
  axis [mechanical_design].
- A sensor box around a camera has an opening or a transparent lid opposite the lens, and no
  opaque object covers the lens — proven with a `get_snapshot` along the optical axis
  [mechanical_design].
- The joint of a pair sits in their CONTACT ZONE — the shared mating interface, bearing seat,
  shaft/bore, flange or clevis — never floating between separated links or buried in one body
  [joints].
- Positions are set on the robot's LINKS and JOINTS, never on the source objects: a link is a
  reference to its source with its OWN placement (cumulative parent-joint `Origin` × its
  `MountedPlacement`), while the source is only the geometry sample and is hidden in the 3D view
  [robot_design].
- EVERY part of the robot has its OWN link and is positioned ONLY through it, because the sources
  are hidden; the ONLY exceptions are fasteners and wires, which have no link and are positioned
  as their source objects in ABSOLUTE coordinates [robot_design].
- A MANUAL placement sets the parent joint FIRST and the link SECOND (the joint `Origin` is the
  frame of the link's `MountedPlacement`), and the joint sits STRICTLY at the contact point with
  the parent link; `set_placement_between` and `set_placement_between_sensor_link_and_parent` do
  both at once and are preferred [positioning].
- The tree is CUMULATIVE: a joint is set into its position and orientation BEFORE the link body is
  oriented around it, and the tree is worked from the root downwards — a joint corrected later
  drags its whole subtree [robot_design].
- The parent joint of a SENSOR sits strictly on the camera LENS or the lidar SCANNING ORGAN, never
  on the housing, bracket or pedestal top [sensors].
- Every connection is proven on BOTH objects: the mounting holes enumerated on each of the two
  parts, matched one-to-one, and their axes checked for COAXIALITY in the assembled position
  [mechanical_design].
- EVERY part of a composite link is checked with `check_overlap` against the NEARBY bodies,
  before installation and after each `modify_object`; an intersection sends the part BACK for
  rework of its SEATING PLACE, never of the placement [inspection].
- Created and modified objects are checked in the call RIGHT AFTER they appear: `get_snapshot`
  from `front`, `top` and `left`, then `isometric` (a housing also with the lid off)
  [inspection].
- Every movable joint has an ACTUATOR chosen for its task and recorded with its numbers
  [step_parts] §4; its seats, fasteners and any transmission are designed into the neighbouring
  links [actuators]; every ready-made part is measured before its neighbour is designed
  [step_parts].
- Every fastener is its OWN object in the `fasteners` folder, never inside a `Cross::Link`; every
  bolt has its hole in BOTH parts [mechanical_design].
- A housing is designed FROM its measured content: layout first, walls after, at least 5 mm
  between electronic components, a removable lid on standard screws, and every layer of a stack
  a separate object on its own screws [mechanical_design].
- Every housing comes apart into at least TWO separate parts with coaxial fastening holes, so the
  interior is reachable with the robot assembled; a closed one-piece shell is a defect
  [mechanical_design].
- Every separate part of a housing is drilled on BOTH adjacent parts — one hole per fastener, same
  pitch, coaxial when assembled — so the parts can really be screwed together [mechanical_design].
- Every actuator has a SEAT and is bolted down by the housing's RESPONSE holes, one per actuator
  hole, coaxial with its own in the assembled position [mechanical_design].
- A HUB / DIRECT-DRIVE motor is inspected with `get_snapshot` BEFORE a wheel is modelled: an
  in-wheel motor already carries the rim, tyre and tread, so the motor IS the wheel and no separate
  wheel is modelled; only a bare servo/gearmotor gets a modelled wheel [mechanical_design].
- Every fastener HOLDER — boss, standoff, insert seat, clip, cradle, strap, nut plate, lid seat or
  deck standoff — is CONNECTED to the body it serves (grown out of it or bolted to it), never
  floating in the air or touching at a point, or it carries no load [mechanical_design].
- A fastener-holder post standing within **1 cm** of a housing wall is grown **FLUSH against that
  wall** over its whole height, so it stiffens the wall as a rib instead of loading it through a
  small footprint; a post left 1–10 mm off the wall is a defect [mechanical_design].
- No two bodies interpenetrate; a ready-made part is never cut, shortened or moved to hide an
  interference — the modelled neighbour is adapted instead [mechanical_design].
- Every sensor has its OWN link WITH its `create_sensor`, nothing blocks a field of view, a lidar
  sits on a pedestal, the parent joint of every sensor orients it and is photographed after
  installation and after every correction [sensors].
- Every board is a real catalog part inside a housing, seated on holes COAXIAL with its own
  mounting holes (or fixed in a seat when it has none), the battery is sized from the power
  budget, every connection has a decided interface and a real cable, and the harness lives in
  `WiringHarnesses` with spatial names — never as a robot link [electronics] [mechanical_design].
- Every wire carries its FUNCTION colour (red power, black ground, yellow +12 V, orange +5 V,
  blue data, green sensor, white PWM, purple analog, brown motor, gray signal ground), one colour
  per function and the colour named in the label and the BOM [electronics].
- The robot is buildable in the PHYSICAL world: every screw head is reachable by a tool at some
  stage of the assembly, and no head is buried in a monolithic body [mechanical_design].
- PCB links get `MaterialNotCalculate = True` before the mass run and are listed in the report
  [materials].
- The build closes with `doc_recompute()` clean, the two `Spreadsheet` tables filled, the
  sources hidden again, and `set_robot_visible(robot)` as the LAST call [general_algorithm]
  [create_robot].
- Nothing is accepted from a tool result alone: snapshots prove the looks, `measure_geometry`
  the sizes, `doc_recompute()` the health [general_algorithm].
""",
}

#: Concatenation order of the per-topic snippets for ``topic='all'`` — also the
#: reading order. ``approach_to_work`` opens the set (mode and hard gates), then
#: ``general_algorithm`` (the source of truth), then the per-topic reference of
#: every build step (``electronics`` with the boards and the camera module after
#: the sensors), then ``tools_descriptions`` (the per-tool reference) and
#: ``best_practices`` closes it. Every topic is listed exactly once, so ``all`` is
#: the complete instruction set without a reprint of any rule.
_INSTRUCTIONS_FULL_TOPIC_ORDER: list[str] = [
    'approach_to_work',
    'general_algorithm',
    'step_parts',
    'actuators',
    'mechanical_design',
    'create_robot',
    'robot_design',
    'positioning',
    'joints',
    'collisions',
    'materials',
    'controllers',
    'sensors',
    'electronics',
    'inspection',
    'tools_descriptions',
    'best_practices',
]

#: Full agent instructions, returned by ``instructions_to_work_with_tools`` for
#: ``topic='all'``. Built by concatenating every snippet of
#: ``_INSTRUCTIONS_FULL_TOPIC_ORDER`` (nothing is left out); edit
#: ``_INSTRUCTIONS_BY_TOPIC``, not this constant.
_INSTRUCTIONS_FULL = '\n'.join(
    _INSTRUCTIONS_BY_TOPIC[topic]
    for topic in _INSTRUCTIONS_FULL_TOPIC_ORDER
)


def instructions_to_work_with_tools(topic: str = 'all') -> dict[str, Any]:
    """Return the agent instructions; read all first,
    then must read topic plus its [linked] topics before work on topic."""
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
    # ('create_lcs', create_lcs),
    ('set_placement_vision_mode', set_placement_vision_mode),
    ('set_robot_visible', set_robot_visible),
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
    ('download_step_part_to_doc', download_step_part_to_doc),
    ('create_object', create_object),
    ('modify_object', modify_object),
    ('get_objects_info_via_api', get_objects_info_via_api),
    # ('create_objects_by_code', create_objects_by_code),
    ('delete_objects', delete_objects),
    ('instructions_to_work_with_tools', instructions_to_work_with_tools),
]


#: Tools that return MCP content blocks instead of a JSON-able dict. Their
#: result must not be passed through ``_json_safe``.
_RAW_RESULT_TOOLS = frozenset({'get_snapshot'})

#: Tools whose result does not have ONE fixed shape: ``get_snapshot`` returns
#: content blocks, the code-running tools (``create_object``, ``modify_object``,
#: ``get_objects_info_via_api``) return a success dict on success and an error
#: dict with DIFFERENT keys on failure. Registering them with structured output
#: would freeze one key set and the other variant would then fail pydantic
#: validation AFTER the tool had already run, so they stay unstructured and the
#: agent reads the JSON object itself.
_NO_STRUCTURED_OUTPUT_TOOLS = frozenset({
    'get_snapshot',
    'create_object',
    'modify_object',
    'get_objects_info_via_api',
})


def _metadata_factory() -> Any:
    """Return the SDK helper that turns a function into an argument model.

    The MCP SDK models a tool's arguments ONCE, when the tool is registered,
    and validates every later call against that model. ``func_metadata`` is
    what ``Tool.from_function`` uses to build it. Its import path differs
    between the SDK layouts (``mcpserver`` in mcp 2.x, ``fastmcp`` before it),
    so both are tried; ``None`` means the SDK could not be located.
    """
    import importlib

    for path in (
        'mcp.server.mcpserver.utilities.func_metadata',
        'mcp.server.fastmcp.utilities.func_metadata',
    ):
        try:
            module = importlib.import_module(path)
        except Exception:  # noqa: BLE001 - another layout, try the next one.
            continue
        factory = getattr(module, 'func_metadata', None)
        if factory is not None:
            return factory
    return None


def _server_module() -> Any:
    """Return the loaded ``server`` module of this package, if any."""
    import sys

    parent = __name__.rsplit('.', 1)[0]
    candidate = sys.modules.get(parent + '.server')
    if candidate is not None and hasattr(candidate, '_REGISTERED_TOOLS'):
        return candidate
    for module in list(sys.modules.values()):
        if getattr(module, '_REGISTERED_TOOLS', None) is not None:
            return module
    return None


def _running_mcp_server() -> Any:
    """Return the ``MCPServer`` of the running HTTP server, if it is up."""
    server_module = _server_module()
    if server_module is None:
        return None
    holder = getattr(server_module, '_server', None)
    if holder is None:
        getter = getattr(server_module, 'get_server', None)
        try:
            holder = getter() if callable(getter) else None
        except Exception:  # noqa: BLE001 - the singleton has not been built.
            holder = None
    return getattr(holder, '_mcp', None)


def _registered_tool_objects(mcp: Any) -> dict[str, Any]:
    """Return the SDK ``Tool`` objects registered on ``mcp``, keyed by name."""
    for attr in ('_tool_manager', '_tools_manager', 'tool_manager'):
        manager = getattr(mcp, attr, None)
        if manager is None:
            continue
        tools = getattr(manager, '_tools', None)
        if isinstance(tools, dict):
            return dict(tools)
    return {}


def _refresh_live_tool_schemas() -> int:
    """Re-describe the tools registered on the RUNNING MCP server.

    The MCP SDK freezes each tool's pydantic argument model when the tool is
    registered, and ``Tool.run`` validates the incoming arguments against it
    before calling the function. The server's file watcher only copies fresh
    bytecode into the registered functions, so the OLD signature stays in
    force: after a parameter RENAME (``isolate``/``hide_all_objects`` ->
    ``isolate_object``) the stale model still passes the old keyword, the
    wrapper accepts it, the renamed function rejects it, and the agent gets a
    bare ``Error executing tool <name>`` pointing at nothing.

    This module IS the file the watcher reloads, so it repairs that itself:
    every tool whose model no longer matches the freshly loaded signature has
    its ``fn_metadata`` (and the derived JSON schema) rebuilt. Called at import
    time, which is a no-op unless the server is already running.

    Returns the number of tools whose argument model was rebuilt.
    """
    mcp = _running_mcp_server()
    if mcp is None:
        return 0
    factory = _metadata_factory()
    if factory is None:
        return 0
    registered = _registered_tool_objects(mcp)
    if not registered:
        return 0
    fresh_tools = dict(get_tools())
    refreshed = 0
    for name, tool in registered.items():
        fresh = fresh_tools.get(name)
        if fresh is None:
            continue
        structured = False if name in _NO_STRUCTURED_OUTPUT_TOOLS else None
        try:
            metadata = factory(
                fresh, skip_names=[], structured_output=structured,
            )
            frozen = set(tool.fn_metadata.arg_model.model_fields)
            current = set(metadata.arg_model.model_fields)
        except Exception:  # noqa: BLE001 - a signature the SDK cannot model.
            continue
        if frozen == current:
            continue
        try:
            tool.fn_metadata = metadata
        except Exception:  # noqa: BLE001 - a read-only attribute.
            continue
        try:
            tool.parameters = metadata.arg_model.model_json_schema(
                by_alias=True,
            )
        except Exception:  # noqa: BLE001 - the schema cache is optional.
            pass
        # ``output_schema`` is a cached_property over ``fn_metadata``: drop it
        # so it is derived from the new metadata on the next read.
        cache = getattr(tool, '__dict__', None)
        if isinstance(cache, dict):
            cache.pop('output_schema', None)
        refreshed += 1
    return refreshed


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


# A reload of this module is how an edited tool file takes effect, and the
# registered argument model is NOT refreshed by that path (see
# ``_refresh_live_tool_schemas``): repair it here, while the fresh signatures
# are the ones in this module's namespace. No-op without a running server.
try:
    _refresh_live_tool_schemas()
except Exception:  # noqa: BLE001 - a tool edit must never break the import.
    pass


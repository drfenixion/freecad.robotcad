from __future__ import annotations

import FreeCAD as fc

import FreeCADGui as fcgui

from ..freecad_utils import message
from ..freecad_utils import validate_types
from ..wb_utils import move_placement
from ..wb_utils import is_joint
from ..wb_utils import is_link
from ..gui_utils import tr
from ..freecad_utils import is_lcs


# Stubs and type hints.
from ..joint import Joint
from ..link import Link
DO = fc.DocumentObject
CrossLink = Link
CrossJoint = Joint
LCS = DO  # Local coordinate systen, TypeId == "PartDesign::CoordinateSystem"


class _SetCROSSPlacementInAbsoluteCoordinatesCommand:
    """Command to set the placement of a Link or a Joint.

    Command to set the mounted placement of a Link or the Origin of a Joint in absolute coordinates
    (improved version of Set Placement).

    """

    def GetResources(self):
        return {
            'Pixmap': 'set_cross_placement_in_absolute_coordinates.svg',
            'MenuText': tr('Set placement - as group'),
            'Accel': 'P, G',
            'ToolTip': tr(
                'Set the Mounted Placement of a link or the Origin of a joint.\n'
                '\n'
                'Select (with Ctlr) either:\n'
                '  a) a CROSS::Link, any (first reference), any (second reference)\n'
                '  b) a CROSS::Joint, any (first reference), any (second reference)\n'
                '\n'
                'This will move first reference to position of second reference\n'
                'and binded system (first reference + Link or Joint) will moved respectively.\n'
                'LCS is convenient as reference because of configurable orientation.',
            ),
        }

    def IsActive(self):
        return bool(fcgui.Selection.getSelection())

    def Activated(self):
        doc = fc.activeDocument()
        selection_ok = False
        selection_link = False
        selection_joint = False
        try:
            cross_link, orienteer1, orienteer2 = validate_types(
                fcgui.Selection.getSelection(),
                ['Cross::Link', 'Any', 'Any'],
            )
            selection_ok = True
            selection_link = True
        except RuntimeError:
            pass

        if not selection_ok:
            try:
                cross_joint, orienteer1, orienteer2 = validate_types(
                    fcgui.Selection.getSelection(),
                    ['Cross::Joint', 'Any', 'Any'],
                )
                selection_ok = True
                selection_joint = True
            except RuntimeError:
                pass

        if not selection_ok:
            message(
                tr('Select either\n'
                   '  a) a CROSS::Link, any (first orienteer), any (second orienteer) \n'
                   '  b) a CROSS::Joint, any (first orienteer), any (second orienteer).\n'),
                gui=True,
            )
            return

        # for work with subelement
        sel = fcgui.Selection.getSelectionEx("", 0)
        orienteer1_sub_element = sel[1]

        try:
            orienteer2_sub_element = sel[2]
        except:
            # split groupped selection
            base_obj = sel[1]

            class SubElementProxy:
                """Pseudo-SelectionObject."""
                
                __slots__ = ('BaseObj', 'Object', 'TypeId', 'SubElementNames', 'PickedPoint')
                
                def __init__(self, base_obj, obj, sub_element_name, picked_point=None):
                    self.BaseObj = base_obj
                    self.Object = obj
                    self.TypeId = obj.TypeId
                    self.SubElementNames = sub_element_name
                    self.PickedPoint = picked_point
                
                def isDerivedFrom(self, type_name: str) -> bool:
                    return self.BaseObj.isDerivedFrom(type_name)
                              
                def __repr__(self):
                    return f"SubElementProxy({self.TypeId}.{self.SubElementNames})"

            orienteer1_sub_element = SubElementProxy(
                base_obj,
                base_obj.Object,
                base_obj.SubElementNames[0],
                base_obj.PickedPoints[0] if hasattr(base_obj, 'PickedPoints') and len(base_obj.PickedPoints) > 0 else None
            )

            orienteer2_sub_element = SubElementProxy(
                base_obj,
                base_obj.Object,
                base_obj.SubElementNames[1],
                base_obj.PickedPoints[1] if hasattr(base_obj, 'PickedPoints') and len(base_obj.PickedPoints) > 1 else None
            )   

        if not is_lcs(orienteer1) and not is_joint(orienteer1) and not is_link(orienteer1):
            orienteer1 = orienteer1_sub_element
        if not is_lcs(orienteer2) and not is_joint(orienteer2) and not is_link(orienteer2):
            orienteer2 = orienteer2_sub_element

        if selection_link:
            doc.openTransaction(tr("Set link's mounted placement"))
            move_placement(doc, cross_link, 'MountedPlacement', orienteer1, orienteer2)
            doc.commitTransaction()
        elif selection_joint:
            doc.openTransaction(tr("Set joint's origin"))
            move_placement(doc, cross_joint, 'Origin', orienteer1, orienteer2)
            doc.commitTransaction()
        doc.recompute()


fcgui.addCommand('SetCROSSPlacementInAbsoluteCoordinates', _SetCROSSPlacementInAbsoluteCoordinatesCommand())

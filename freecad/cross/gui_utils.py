"""Utility functions to work with FreeCAD's Gui."""

from __future__ import annotations

import FreeCAD as fc

_qtgui = None


def _get_qtgui():
    """Import the Qt GUI module only when it is actually needed."""
    global _qtgui
    if _qtgui is None:
        try:
            from PySide import QtGui  # FreeCAD's PySide!
        except ImportError:  # pragma: no cover
            from PySide6 import QtGui
        _qtgui = QtGui
    return _qtgui


def tr(text: str) -> str:
    """Translate a string for the RobotCAD workbench.

    The GUI state is checked at call time, because this module is imported
    before the GUI is up (``FreeCAD.GuiUp == 0``) during FreeCAD start-up.
    """
    if not getattr(fc, 'GuiUp', False):
        return text
    return _get_qtgui().QApplication.translate('cross', text)

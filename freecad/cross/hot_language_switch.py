"""Hot language switching for the RobotCAD workbench.

FreeCAD's ``Gui::PythonCommand`` caches the dictionary returned by
``GetResources()`` when the command is registered and reuses that object for
the rest of the session.  Consequently menu texts, tooltips and status tips
stay in the language that was active at start-up, even after FreeCAD installs
a new translator (Preferences dialog or ``FreeCADGui.setLocale()``).

This module makes RobotCAD retranslate itself without restarting FreeCAD:

1. ``FreeCADGui.addCommand`` is wrapped so every RobotCAD command returns one
   persistent dictionary from ``GetResources()``.  On a language change that
   dictionary is updated in place, which FreeCAD reads live.
2. An application-level event filter listens to ``QEvent.LanguageChange``.
   FreeCAD emits a storm of these events synchronously while swapping the
   translator, so the refresh is debounced with ``QTimer.singleShot(0)``.
3. The refresh updates every cached dictionary, refreshes the workbench texts
   and sends a synthetic ``LanguageChange`` event to the main window.
   ``MainWindow::changeEvent`` then calls ``languageChange()`` on every
   command, which applies the refreshed resources to the existing QActions.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import FreeCADGui as fcgui

try:
    from PySide import QtCore  # FreeCAD's PySide.
except ImportError:  # pragma: no cover - PySide6 fallback.
    try:
        from PySide6 import QtCore
    except ImportError:
        QtCore = None

_PACKAGE_NAME = __package__ or 'freecad.cross'


def _event_type(event_name: str):
    """Return ``QEvent.<event_name>`` for both PySide and PySide6."""
    if QtCore is None:
        return None
    event_types = getattr(QtCore.QEvent, 'Type', QtCore.QEvent)
    return getattr(event_types, event_name, None)


_LANGUAGE_CHANGE = _event_type('LanguageChange')


def _is_robotcad_command(command) -> bool:
    """Return True if ``command`` is defined by the RobotCAD workbench."""
    module_name = getattr(type(command), '__module__', '') or ''
    return (
        module_name == _PACKAGE_NAME
        or module_name.startswith((_PACKAGE_NAME + '.', 'freecad.robotcad.'))
    )


@dataclass
class _WatchedCommand:
    """A RobotCAD command with a persistent, refreshable resource cache."""

    name: str
    command: object
    get_resources: Callable[[], dict]
    cache: dict

    @classmethod
    def create(cls, name: str, command) -> _WatchedCommand | None:
        """Wrap ``command.GetResources()`` to return a mutable cache dict."""
        original = getattr(command, 'GetResources', None)
        if original is None or getattr(original, '_robotcad_hot_switch', False):
            return None

        watched = cls(name=name, command=command, get_resources=original, cache={})

        def get_resources(_original=original, _watched=watched):
            _watched.refresh()
            return _watched.cache

        get_resources._robotcad_hot_switch = True
        try:
            command.GetResources = get_resources
        except Exception:  # noqa: BLE001 - read-only command object.
            return None
        return watched

    def refresh(self) -> None:
        """Recompute the resources and update the persistent dictionary."""
        try:
            fresh = self.get_resources()
        except Exception:  # noqa: BLE001 - never break command registration.
            return
        if isinstance(fresh, dict):
            self.cache.clear()
            self.cache.update(fresh)


if QtCore is not None:

    class _LanguageChangeFilter(QtCore.QObject):
        """Forward application-wide LanguageChange events to a callback."""

        def __init__(self, on_language_change: Callable[[], None]):
            super().__init__()
            self._on_language_change = on_language_change

        def eventFilter(self, obj, event):  # noqa: N802 - Qt naming.
            try:
                if event.type() == _LANGUAGE_CHANGE:
                    self._on_language_change()
            except Exception:  # noqa: BLE001 - ignore malformed events.
                pass
            return False

else:  # pragma: no cover - Qt is always available inside FreeCAD GUI.
    _LanguageChangeFilter = None


class _LanguageSwitcher:
    """Keep RobotCAD command and workbench texts in sync with the language."""

    def __init__(self) -> None:
        self._commands: dict[str, _WatchedCommand] = {}
        self._workbench = None
        self._event_filter = None
        self._refresh_scheduled = False
        self._applying = False

    def install(self) -> None:
        """Install command wrapping and the LanguageChange watcher.

        Safe to call repeatedly; it does nothing once installed.
        """
        try:
            self._wrap_add_command()
            self._install_event_filter()
        except Exception:  # noqa: BLE001 - hot switching is optional.
            pass

    def register_workbench(self, workbench_class, instance, tooltip_getter) -> None:
        """Register the workbench whose ToolTip follows the active language.

        ``tooltip_getter`` is a zero-argument callable returning the translated
        workbench tooltip.
        """
        self._workbench = (workbench_class, instance, tooltip_getter)

    def _wrap_add_command(self) -> None:
        """Wrap ``FreeCADGui.addCommand`` to watch RobotCAD commands."""
        current = fcgui.addCommand
        if getattr(current, '_robotcad_hot_switch', False):
            return
        original_add_command = current

        def robotcad_add_command(name, command, *args, **kwargs):
            if _is_robotcad_command(command):
                try:
                    self._watch_command(name, command)
                except Exception:  # noqa: BLE001 - keep the workbench loadable.
                    pass
            return original_add_command(name, command, *args, **kwargs)

        robotcad_add_command._robotcad_hot_switch = True
        fcgui.addCommand = robotcad_add_command

    def _watch_command(self, name: str, command) -> None:
        watched = _WatchedCommand.create(name, command)
        if watched is None:
            return
        # A command can be registered again (e.g. after a module reload), so
        # keep only the currently registered instance for this name.
        self._commands[name] = watched

    def _install_event_filter(self) -> None:
        if self._event_filter is not None or _LANGUAGE_CHANGE is None:
            return
        if _LanguageChangeFilter is None:
            return
        app = QtCore.QCoreApplication.instance()
        if app is None:
            return
        self._event_filter = _LanguageChangeFilter(self._schedule_refresh)
        app.installEventFilter(self._event_filter)

    def _schedule_refresh(self) -> None:
        """Debounce the LanguageChange storm and refresh once it settles."""
        if self._refresh_scheduled or self._applying or QtCore is None:
            return
        self._refresh_scheduled = True
        try:
            QtCore.QTimer.singleShot(0, self._apply_language)
        except Exception:  # noqa: BLE001 - fall back to an immediate refresh.
            self._refresh_scheduled = False
            self._apply_language()

    def _apply_language(self) -> None:
        """Apply the newly active language to commands and the workbench."""
        self._refresh_scheduled = False
        if self._applying:
            return
        self._applying = True
        try:
            for watched in list(self._commands.values()):
                watched.refresh()
            self._refresh_workbench_tooltip()
            self._send_language_change_to_main_window()
        except Exception:  # noqa: BLE001 - never propagate into Qt event loop.
            pass
        finally:
            self._applying = False

    def _refresh_workbench_tooltip(self) -> None:
        if self._workbench is None:
            return
        workbench_class, instance, tooltip_getter = self._workbench
        try:
            tooltip = tooltip_getter()
            workbench_class.ToolTip = tooltip
            if instance is not None:
                instance.ToolTip = tooltip
        except Exception:  # noqa: BLE001 - translations are optional.
            pass

    def _send_language_change_to_main_window(self) -> None:
        """Let FreeCAD reapply command resources to the existing QActions."""
        if QtCore is None or _LANGUAGE_CHANGE is None:
            return
        try:
            main_window = fcgui.getMainWindow()
            if main_window is not None:
                QtCore.QCoreApplication.sendEvent(
                    main_window, QtCore.QEvent(_LANGUAGE_CHANGE),
                )
        except Exception:  # noqa: BLE001 - nothing to reapply.
            pass


_switcher = _LanguageSwitcher()


def install() -> None:
    """Install hot language switching for RobotCAD (idempotent)."""
    _switcher.install()


def register_workbench(workbench_class, instance, tooltip_getter) -> None:
    """Register the workbench whose ToolTip follows the active language.

    ``tooltip_getter`` is a zero-argument callable returning the translated
    workbench tooltip.
    """
    _switcher.register_workbench(workbench_class, instance, tooltip_getter)

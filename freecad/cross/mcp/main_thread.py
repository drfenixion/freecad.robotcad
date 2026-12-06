"""Qt bridge to run FreeCAD operations on the main GUI thread.

The MCP HTTP server runs in a background thread. FreeCAD's document and GUI
APIs (``fc.activeDocument()``, ``fcgui.Selection``, ...) must only be called
from the main GUI thread. This module provides ``run_on_main_thread()`` which
schedules a callable on the main thread via a QObject signal/slot (queued
connection) and blocks the calling (background) thread until the result is
available.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Optional

import FreeCAD as fc

try:
    from PySide import QtCore
except ImportError:
    from PySide6 import QtCore


class _MainThreadInvoker(QtCore.QObject):
    """QObject living in the main thread that executes callables."""

    _request = QtCore.Signal(object)

    def __init__(self) -> None:
        super().__init__()
        self._request.connect(self._execute)

    def _execute(self, payload: dict) -> None:
        """Run the callable and store the result (main thread)."""
        fn = payload['fn']
        args = payload['args']
        kwargs = payload['kwargs']
        result_holder = payload['result_holder']
        try:
            result_holder['result'] = fn(*args, **kwargs)
            result_holder['error'] = None
        except Exception as exc:  # noqa: BLE001 - propagate to caller thread.
            result_holder['result'] = None
            result_holder['error'] = exc
        result_holder['done'] = True


#: The invoker must live in the main thread. It is created eagerly at import
#: time, which happens on the main thread when the workbench loads.
_invoker: Optional[_MainThreadInvoker] = None

#: Python ident of the main thread, recorded when the invoker is created on it.
#: Comparing ``threading.get_ident()`` is immune to PySide wrapper-identity
#: quirks and works on every FreeCAD/PySide version.
_MAIN_THREAD_ID: Optional[int] = None

if getattr(fc, 'GuiUp', False):
    _invoker = _MainThreadInvoker()
    _app = QtCore.QCoreApplication.instance()
    # ``==`` compares the underlying C++ QThread, so it also holds when PySide
    # hands out distinct Python wrappers for the same thread.
    if _app is not None and QtCore.QThread.currentThread() == _app.thread():
        _MAIN_THREAD_ID = threading.get_ident()


def _main_thread() -> Optional[QtCore.QThread]:
    """Return the Qt main thread, or ``None`` when there is no QApplication.

    ``QCoreApplication.instance()`` is safe to call from ANY thread. This is
    deliberately used instead of ``FreeCADGui.getMainWindow()``: FreeCAD 26.3+
    rejects that GUI API outside the main thread and raises an uncaught
    ``Py::RuntimeError`` that aborts the whole process.
    """
    app = QtCore.QCoreApplication.instance()
    if app is None:
        return None
    return app.thread()


def _is_main_thread() -> bool:
    """Return ``True`` when the caller runs on the Qt main thread."""
    if _MAIN_THREAD_ID is not None:
        return threading.get_ident() == _MAIN_THREAD_ID
    # The module was imported off the main thread (unusual): fall back to Qt.
    main_thread = _main_thread()
    if main_thread is None:
        return True  # No QApplication: no thread affinity to respect.
    return QtCore.QThread.currentThread() == main_thread


def _ensure_invoker() -> _MainThreadInvoker:
    """Return the singleton invoker, living in the main thread."""
    global _invoker
    if _invoker is None:
        # Fallback: create it now. If this happens on a worker thread the
        # invoker is moved to the main thread below.
        _invoker = _MainThreadInvoker()
    main_thread = _main_thread()
    if main_thread is not None and _invoker.thread() != main_thread:
        # Only the owning thread may move a QObject; when the invoker was
        # created on this (worker) thread, hand it over to the main thread so
        # the queued signal is delivered there.
        if QtCore.QThread.currentThread() == _invoker.thread():
            _invoker.moveToThread(main_thread)
    return _invoker


def _describe_exception(exc: BaseException) -> str:
    """Return a non-empty, human-readable description of ``exc``.

    FreeCAD's C++ layer frequently raises exceptions carrying an EMPTY
    message (``RuntimeError()``). The MCP SDK then forwards ``str(exc)`` to the
    agent, which sees a bare ``Error executing tool <name>`` with no reason at
    all. Naming the class here guarantees the agent always gets a hint.
    """
    name = f'{type(exc).__module__}.{type(exc).__name__}'
    text = str(exc).strip()
    if text:
        return text
    args = getattr(exc, 'args', ())
    if args:
        return f'{name}: {args!r}'
    return f'{name} (raised without a message)'


def _guard_messages(fn: Callable[..., Any]) -> Callable[..., Any]:
    """Wrap ``fn`` so modal message boxes are suppressed while it runs.

    Many workbench helpers (placement, LCS creation, joint/link proxies, ...)
    report problems by opening a modal ``QMessageBox`` through
    ``freecad_utils.message``/``warn``/``error`` with ``gui=True``. When such a
    helper is used by an MCP tool, that dialog would block the GUI thread — and
    therefore the tool call waiting for it — until a human clicked "OK".

    While ``fn`` runs, the GUI dialogs are suppressed (only the console output
    remains) and the emitted messages are recorded. If ``fn`` raises, or
    returns a falsy result (``False``/``None``) together with recorded
    messages, a ``RuntimeError`` carrying the recorded text is raised, so the
    MCP agent receives the actual reason of the failure.
    """

    def _wrapped(*args: Any, **kwargs: Any) -> Any:
        from ..freecad_utils import (
            consume_recorded_messages,
            set_gui_messages_suppressed,
        )
        from .errors import enrich_error

        def _texts() -> list[str]:
            return [
                m['text'] for m in consume_recorded_messages() if m.get('text')
            ]

        set_gui_messages_suppressed(True, record=True)
        try:
            result = fn(*args, **kwargs)
        except Exception as exc:  # noqa: BLE001 - re-raised, enriched below.
            messages = _texts()
            if not str(exc).strip():
                # An empty message would reach the agent as a bare
                # "Error executing tool ..." with no reason: add the class
                # name so the failure is at least identifiable.
                messages.insert(0, _describe_exception(exc))
            if messages:
                # Keep the exception class: an anticipated ``ToolError`` must
                # stay one, otherwise the SDK logs a full traceback at ERROR.
                raise enrich_error(exc, messages) from exc
            raise
        finally:
            # Always restore the user-facing GUI behaviour, even when a dialog
            # was opened while the tool ran (per-link errors, unsupported
            # objects, ...) or the tool raised.
            set_gui_messages_suppressed(False)
        messages = _texts()
        if messages and (result is False or result is None):
            raise RuntimeError('\n'.join(messages))
        if messages and isinstance(result, dict):
            # Surface non-fatal messages (e.g. per-link errors) to the agent
            # without turning a successful result into an error.
            result.setdefault('messages', messages)
        return result

    return _wrapped


def run_on_main_thread(
    fn: Callable[..., Any],
    *args: Any,
    timeout: float = 300.0,
    **kwargs: Any,
) -> Any:
    """Run ``fn(*args, **kwargs)`` on the main GUI thread and return its result.

    If the current thread is the main thread, ``fn`` is called directly.
    Otherwise the callable is queued to the main thread and this thread blocks
    (with a small sleep) until the result is available.

    Raises:
        RuntimeError: If the callable raised an exception (re-raised here) or
            if the timeout is exceeded.
    """
    # Suppress the modal message boxes opened by the workbench helpers and
    # record their text, so an automated MCP caller is never blocked by a
    # dialog and always gets the reason of a failure back.
    guarded = _guard_messages(fn)

    if not getattr(fc, 'GuiUp', False):
        # No GUI: run directly.
        return guarded(*args, **kwargs)

    if _is_main_thread():
        return guarded(*args, **kwargs)

    invoker = _ensure_invoker()
    result_holder: dict[str, Any] = {
        'done': False,
        'result': None,
        'error': None,
    }
    payload = {
        'fn': guarded,
        'args': args,
        'kwargs': kwargs,
        'result_holder': result_holder,
    }
    # Emit from the background thread; the queued connection delivers the
    # signal to the main thread's event loop.
    invoker._request.emit(payload)

    deadline = time.monotonic() + timeout
    while not result_holder['done']:
        if time.monotonic() > deadline:
            raise RuntimeError(
                f'Timeout waiting for main-thread execution of {getattr(fn, "__name__", fn)}',
            )
        time.sleep(0.01)

    if result_holder['error'] is not None:
        raise result_holder['error']
    return result_holder['result']
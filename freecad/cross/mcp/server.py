"""MCP server for the RobotCAD workbench.

Builds an ``MCPServer`` (mcp SDK 2.x, formerly FastMCP) with all tools from
``tools_registry`` and runs it over the Streamable HTTP transport in a
background thread inside the FreeCAD process. External agents (VS Code, Claude
Desktop, ...) connect to ``http://127.0.0.1:<port>/mcp``.
"""

from __future__ import annotations

import logging
import threading
from typing import Any, Optional

import FreeCAD as fc

from ..wb_utils import get_workbench_param, set_workbench_param
from .config import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    ENV_MCP_URL,
    MCP_ENDPOINT,
    PREF_MCP_SERVER_HOST,
    PREF_MCP_SERVER_PORT,
)

__all__ = [
    'DEFAULT_HOST',
    'DEFAULT_PORT',
    'ENV_MCP_URL',
    'MCP_ENDPOINT',
    'PREF_MCP_SERVER_HOST',
    'PREF_MCP_SERVER_PORT',
    'McpServer',
    'get_server',
    'get_server_host',
    'get_server_port',
    'get_server_url',
    'set_server_port',
]


def get_server_host() -> str:
    """Return the configured MCP server host."""
    return get_workbench_param(PREF_MCP_SERVER_HOST, DEFAULT_HOST)


def get_server_port() -> int:
    """Return the configured MCP server port."""
    return int(get_workbench_param(PREF_MCP_SERVER_PORT, DEFAULT_PORT))


def set_server_port(port: int) -> None:
    """Persist the MCP server port."""
    # Store as a string: set_param() calls .strip() on non-bool values,
    # and get_server_port() converts back with int().
    set_workbench_param(PREF_MCP_SERVER_PORT, str(int(port)))


def get_server_url() -> str:
    """Return the full MCP endpoint URL."""
    return f'http://{get_server_host()}:{get_server_port()}{MCP_ENDPOINT}'


class _FreeCADConsoleHandler(logging.Handler):
    """Logging handler that writes into the FreeCAD console.

    ``Console.PrintLog`` prints in the default (black) color, while
    ``Console.PrintError`` prints in red. uvicorn/mcp log records at INFO level
    must not look like errors, so they are routed here instead of stderr.
    """

    def emit(self, record: logging.LogRecord) -> None:
        try:
            msg = self.format(record)
            # The FreeCAD console may run in a non-UTF-8 locale (e.g. C/POSIX),
            # where printing a non-ASCII character (an em dash in a tool
            # description, a non-Latin object label, ...) raises
            # UnicodeEncodeError and the whole log line is lost. Degrade the
            # text to ASCII instead of dropping the record.
            try:
                msg.encode('ascii')
            except UnicodeEncodeError:
                msg = msg.encode('ascii', 'replace').decode('ascii')
            if record.levelno >= logging.ERROR:
                fc.Console.PrintError(msg + '\n')
            elif record.levelno >= logging.WARNING:
                fc.Console.PrintWarning(msg + '\n')
            else:
                # INFO and DEBUG: plain (black) console text.
                fc.Console.PrintLog(msg + '\n')
        except Exception:  # noqa: BLE001
            self.handleError(record)


def _configure_logging() -> None:
    """Route MCP/uvicorn logging into the FreeCAD console.

    By default the ``mcp`` and ``uvicorn`` loggers write to stderr, which the
    FreeCAD console renders in red. Attach a handler that prints INFO records
    in the default (black) color and keep the stderr handler away.
    """
    handler = _FreeCADConsoleHandler()
    handler.setFormatter(logging.Formatter('[%(name)s] %(levelname)s: %(message)s'))
    for logger_name in ('mcp', 'uvicorn', 'uvicorn.access', 'robotcad-mcp'):
        logger = logging.getLogger(logger_name)
        logger.handlers = [handler]
        logger.propagate = False
        if logger.level in (logging.NOTSET, 0):
            logger.setLevel(logging.INFO)


def _reload_tools_registry() -> Any:
    """Re-execute ``tools_registry`` from its file and return the module.

    FreeCAD imports the workbench modules ONCE, when it starts, and the server
    registers the tool functions at that moment. A tool edited afterwards would
    keep running the code imported back then: the agent would silently get the
    OLD behaviour, with no error at all (a snapshot that was just fixed still
    coming out wrong is exactly that symptom). The module is therefore
    re-executed on every server start, and every module that re-exported
    ``get_tools`` is re-bound to the fresh function, so restarting the MCP
    server is enough to load an edited tool - no FreeCAD restart.
    """
    import importlib
    import sys

    from . import tools_registry

    stale_get_tools = tools_registry.get_tools
    importlib.reload(tools_registry)
    # ``get_tools`` is re-exported by the package (and used by the agent
    # dialog): aliases bound by an earlier import keep pointing at the old
    # function object, so they are re-bound to the reloaded one.
    for module in list(sys.modules.values()):
        if getattr(module, 'get_tools', None) is stale_get_tools:
            try:
                module.get_tools = tools_registry.get_tools
            except Exception:  # noqa: BLE001 - a read-only module, skip it.
                continue
    return tools_registry


#: Tools registered WITHOUT structured output. Their result has no single fixed
#: shape: ``get_snapshot`` returns MCP content blocks, while
#: ``create_object``/``modify_object``/``get_objects_info_via_api`` return a
#: success dict whose keys differ from the error dict returned on failure. Must
#: stay in sync with ``tools_registry._NO_STRUCTURED_OUTPUT_TOOLS``.
_UNSTRUCTURED_TOOLS = frozenset({
    'get_snapshot',
    'create_object',
    'modify_object',
    'get_objects_info_via_api',
})

#: Function objects registered with the MCP server, keyed by tool name.
_REGISTERED_TOOLS: dict[str, Any] = {}

#: The ``structured_output`` flag each tool was registered with.
_REGISTERED_STRUCTURED: dict[str, bool] = {}

#: The ``MCPServer`` instance, so an edited tool can be re-described in place
#: without rebuilding (and restarting) the server.
_MCP_SERVER_INSTANCE: Any = None

#: The background watcher thread (at most one per process).
_TOOLS_WATCHER: Optional[threading.Thread] = None


def _innermost_tool_function(fn: Any) -> Any:
    """Return the raw tool function behind the registered MCP wrappers.

    ``get_tools`` wraps every tool twice (JSON-safety and error reporting) with
    ``functools.wraps``, so the registered callable is a closure whose
    ``__wrapped__`` chain ends at the actual tool. That innermost function is
    the one whose ``__code__`` carries the implementation.
    """
    seen: set[int] = set()
    current = fn
    while id(current) not in seen:
        seen.add(id(current))
        wrapped = getattr(current, '__wrapped__', None)
        if wrapped is None:
            return current
        current = wrapped
    return current


def _refresh_tool_code(module: Any) -> int:
    """Copy freshly loaded bytecode into the registered tool functions.

    ``importlib.reload`` re-executes a module INTO THE SAME module dictionary,
    so the function objects that are already registered keep seeing the new
    module-level names through ``__globals__`` — only their ``__code__`` is
    still the old one. Copying it (with the defaults) makes every registered
    tool run the new implementation; the wrappers above it are left alone.

    This covers the BODY of a tool only. The argument model the SDK froze at
    registration still describes the OLD parameter names, so a renamed
    parameter needs ``_refresh_tool_schemas`` as well.

    Returns the number of tools whose code was replaced.
    """
    refreshed = 0
    for name, registered in list(_REGISTERED_TOOLS.items()):
        fresh = getattr(module, name, None)
        if fresh is None:
            continue
        target = _innermost_tool_function(registered)
        if target is fresh:
            continue
        try:
            target.__code__ = fresh.__code__
            target.__defaults__ = fresh.__defaults__
            target.__kwdefaults__ = fresh.__kwdefaults__
            target.__doc__ = fresh.__doc__
        except (AttributeError, TypeError):
            continue
        refreshed += 1
    return refreshed


def _func_metadata_factory() -> Any:
    """Return the SDK helper that turns a function into an argument model.

    The SDK models a tool's arguments ONCE, when the tool is registered, and
    validates every later call against that model. A tool whose parameter was
    renamed therefore needs the model rebuilt, which is what ``func_metadata``
    is for. Its import path differs between the SDK layouts (``mcpserver`` in
    mcp 2.x, ``fastmcp`` before it), so both are tried.
    """
    import importlib

    for path in (
        'mcp.server.mcpserver.tools.base',
        'mcp.server.fastmcp.tools.base',
    ):
        try:
            module = importlib.import_module(path)
        except Exception:  # noqa: BLE001 - another layout, try the next one.
            continue
        factory = getattr(module, 'func_metadata', None)
        if factory is not None:
            return factory
    return None


def _locate_tool(mcp: Any, name: str) -> Any:
    """Return the SDK ``Tool`` object registered as ``name`` (best effort)."""
    for attr in ('_tool_manager', '_tools_manager', 'tool_manager'):
        manager = getattr(mcp, attr, None)
        if manager is None:
            continue
        tools = getattr(manager, '_tools', None)
        if isinstance(tools, dict) and name in tools:
            return tools[name]
        getter = getattr(manager, 'get_tool', None)
        if callable(getter):
            try:
                found = getter(name)
            except Exception:  # noqa: BLE001 - not registered here.
                continue
            if found is not None:
                return found
    return None


def _patch_tool_metadata(
    tool: Any, fresh: Any, factory: Any, structured_output: bool,
) -> bool:
    """Rebuild the argument model cached by ``tool`` from ``fresh``.

    Mirrors ``Tool.from_function``: the same ``func_metadata(...)`` call and the
    same ``model_json_schema(by_alias=True)`` that produced the registration.
    """
    try:
        metadata = factory(
            fresh, skip_names=[], structured_output=structured_output,
        )
    except Exception:  # noqa: BLE001 - a signature the SDK cannot model.
        return False
    stored = False
    for attr in ('fn_metadata', '_fn_metadata'):
        if not hasattr(tool, attr):
            continue
        try:
            setattr(tool, attr, metadata)
        except Exception:  # noqa: BLE001 - a read-only attribute.
            continue
        stored = True
    if not stored:
        return False
    model = getattr(metadata, 'arg_model', None)
    if model is None:
        model = getattr(metadata, '_arg_model', None)
    if model is not None and hasattr(tool, 'parameters'):
        try:
            tool.parameters = model.model_json_schema(by_alias=True)
        except Exception:  # noqa: BLE001 - the schema cache is optional.
            pass
    # ``output_schema`` is a ``cached_property`` over ``fn_metadata``: drop the
    # cached value so it is derived from the new metadata on the next read.
    cache = getattr(tool, '__dict__', None)
    if isinstance(cache, dict):
        cache.pop('output_schema', None)
    return True


def _refresh_tool_schemas(module: Any) -> int:
    """Re-describe the registered tools after their file was edited.

    ``_refresh_tool_code`` only replaces bytecode. The SDK keeps the pydantic
    model of each tool's arguments built when the tool was REGISTERED, and
    ``Tool.run`` validates the incoming arguments against it before calling the
    function. After a RENAME (``isolate``/``hide_all_objects`` ->
    ``isolate_object``) that stale model still passes the old keyword, the call
    dies with ``Error executing tool <name>`` and the agent sees a failure that
    has nothing to do with the new code. The model is therefore rebuilt from the
    freshly loaded function, and the tool is registered again when its internals
    cannot be reached.

    Returns the number of tools whose argument model was rebuilt.
    """
    mcp = _MCP_SERVER_INSTANCE
    if mcp is None:
        return 0
    factory = _func_metadata_factory()
    refreshed = 0
    for name, registered in list(_REGISTERED_TOOLS.items()):
        fresh = getattr(module, name, None)
        if fresh is None or _innermost_tool_function(registered) is fresh:
            continue
        structured = _REGISTERED_STRUCTURED.get(name, True)
        tool = _locate_tool(mcp, name)
        if tool is not None and factory is not None and _patch_tool_metadata(
            tool, fresh, factory, structured,
        ):
            refreshed += 1
            continue
        try:
            remover = getattr(mcp, 'remove_tool', None)
            if callable(remover):
                remover(name)
            if structured:
                mcp.tool(name=name)(registered)
            else:
                mcp.tool(name=name, structured_output=False)(registered)
        except Exception:  # noqa: BLE001 - the tool stays as it is.
            continue
        refreshed += 1
    return refreshed


def _start_tools_watcher() -> None:
    """Pick up an edited tool file without restarting FreeCAD.

    The workbench is imported once, so a tool edited afterwards would keep
    running the code imported back then, with no error at all: the agent would
    silently get the OLD behaviour (a snapshot that was just fixed still coming
    out wrong is exactly that symptom). The file's mtime is watched; when it
    changes the module is re-executed and the new bytecode is copied into the
    registered functions (see ``_refresh_tool_code``), so the very next call
    runs the edited code.
    """
    global _TOOLS_WATCHER

    if _TOOLS_WATCHER is not None and _TOOLS_WATCHER.is_alive():
        return

    def _watch() -> None:
        import os
        import time

        from . import tools_registry

        def _mtime() -> float:
            try:
                return os.path.getmtime(tools_registry.__file__)
            except (OSError, TypeError):
                return 0.0

        seen = _mtime()
        while True:
            time.sleep(0.5)
            current = _mtime()
            if current == seen:
                continue
            seen = current
            try:
                _reload_tools_registry()
                _refresh_tool_code(tools_registry)
                _refresh_tool_schemas(tools_registry)
            except Exception:  # noqa: BLE001 - a broken edit must not kill it.
                continue

    _TOOLS_WATCHER = threading.Thread(
        target=_watch, name='robotcad-mcp-tools-watcher', daemon=True,
    )
    _TOOLS_WATCHER.start()


def _build_mcp_server():
    """Build and return a configured MCPServer instance with all tools."""
    global _MCP_SERVER_INSTANCE

    from mcp.server import MCPServer

    tools_registry = _reload_tools_registry()
    get_tools = tools_registry.get_tools
    mcp = MCPServer(
        'robotcad-mcp',
        instructions=(
            'Control the RobotCAD workbench: documents, ready-made STEP parts, '
            'robots, links, joints, collisions, sensors and controllers, '
            'placements, materials and joint values, geometry measurement, '
            'overlap checks and 3D view snapshots. Call '
            'instructions_to_work_with_tools first.'
        ),
    )
    _REGISTERED_TOOLS.clear()
    _REGISTERED_STRUCTURED.clear()
    for name, fn in get_tools():
        # Remember the registered function object: an edit to the tool file
        # replaces its ``__code__`` in place (see ``_refresh_tool_code``) and
        # rebuilds its argument model (see ``_refresh_tool_schemas``), so the
        # registration stays valid and the next call runs the new code.
        _REGISTERED_TOOLS[name] = fn
        # ``get_snapshot`` returns MCP content blocks (a text line + an image)
        # and ``create_object``/``modify_object`` return a success dict whose
        # keys differ from the error dict they return on failure: neither has
        # ONE fixed result shape. An unstructured tool forwards the result
        # as-is; a structured one would freeze one key set and reject the other
        # variant with a pydantic error (truncated text instead of the image,
        # in the snapshot case). Keep this set in sync with
        # ``_NO_STRUCTURED_OUTPUT_TOOLS`` in ``tools_registry``.
        structured = name not in _UNSTRUCTURED_TOOLS
        _REGISTERED_STRUCTURED[name] = structured
        if structured:
            mcp.tool(name=name)(fn)
        else:
            mcp.tool(name=name, structured_output=False)(fn)
    _MCP_SERVER_INSTANCE = mcp
    return mcp


def _ensure_mcp_packages() -> None:
    """Make sure the ``mcp`` package is installed, installing it on demand.

    The check was moved out of the workbench ``__init__`` so that the FreeCAD
    start-up does not pay the ``pip install`` cost: the package is installed
    lazily, the first time the MCP tools are used (server start). ``uvicorn``
    comes as a dependency of the official ``mcp`` SDK. Reuses the shared
    ``check_install_package`` helper (same code the workbench uses for its
    other pip dependencies).

    After a fresh install, pure-Python dependencies that FreeCAD/conda already
    imported (e.g. ``typing_extensions``) are reloaded from the
    AdditionalPythonPackages directory: otherwise the stale ``sys.modules``
    entry (old version without ``sentinel``) shadows the freshly installed
    copy and ``import mcp`` fails.
    """
    from ..packages import check_install_package, reload_pure_python_module

    check_install_package('mcp')
    # mcp 2.x requires typing_extensions >= 4.13 (provides `sentinel`).
    reload_pure_python_module('typing_extensions')


class McpServer:
    """Manages the lifecycle of the in-process HTTP MCP server."""

    def __init__(self) -> None:
        self._mcp: Any = None
        self._uvicorn_server: Any = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    @property
    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> str:
        """Start the HTTP MCP server in a background thread.

        Returns the server URL.
        """
        with self._lock:
            if self.is_running:
                return get_server_url()
            # Lazy install: the `mcp` package is installed on the first use
            # of the MCP tools (this call), not at workbench start.
            _ensure_mcp_packages()
            try:
                from mcp.server import MCPServer  # noqa: F401
                import uvicorn
            except ImportError as exc:
                # Diagnostics: show where the conflicting modules actually
                # resolve from, to make the root cause visible.
                import sys as _sys
                import typing_extensions as _te
                _diag = (
                    f'Import error: {exc}\n'
                    f'typing_extensions file: {getattr(_te, "__file__", "?")}\n'
                    f'typing_extensions has sentinel: {hasattr(_te, "sentinel")}\n'
                    f'packages path in sys.path: '
                    f'{[p for p in _sys.path if "AdditionalPythonPackages" in p]}\n'
                )
                raise RuntimeError(
                    'The "mcp" Python package could not be imported after '
                    'installation. Run: pip install mcp\n\n' + _diag,
                ) from exc

            self._mcp = _build_mcp_server()
            # Edited tools take effect on the next call, without a restart.
            _start_tools_watcher()
            app = self._mcp.streamable_http_app()
            host = get_server_host()
            port = get_server_port()
            # INFO records of the MCP server must be printed in the default
            # (black) console color, not red: route the mcp/uvicorn loggers
            # into the FreeCAD console instead of stderr.
            _configure_logging()
            config = uvicorn.Config(
                app,
                host=host,
                port=port,
                log_level='info',
                # Do not let uvicorn install its own stderr handlers.
                log_config=None,
                access_log=False,
            )
            # uvicorn.Server.run() would install signal handlers, which is not
            # allowed from a non-main thread.
            config.install_signal_handlers = False
            self._uvicorn_server = uvicorn.Server(config)

            def _run() -> None:
                self._uvicorn_server.run()

            self._thread = threading.Thread(target=_run, name='robotcad-mcp-http', daemon=True)
            self._thread.start()
            return get_server_url()

    def stop(self) -> None:
        """Stop the HTTP MCP server."""
        with self._lock:
            if self._uvicorn_server is not None:
                self._uvicorn_server.should_exit = True
            if self._thread is not None:
                self._thread.join(timeout=5.0)
            self._thread = None
            self._uvicorn_server = None
            self._mcp = None

    def status(self) -> dict[str, Any]:
        """Return a status dictionary for the UI."""
        return {
            'running': self.is_running,
            'url': get_server_url(),
            'host': get_server_host(),
            'port': get_server_port(),
        }


#: Module-level singleton.
_server: Optional[McpServer] = None
_server_lock = threading.Lock()


def get_server() -> McpServer:
    """Return the module-level McpServer singleton."""
    global _server
    with _server_lock:
        if _server is None:
            _server = McpServer()
        return _server
"""Problem list, safe operator wrapper and add-on reload.

Nothing in the add-on should raise into Blender's UI. Operators go through `safe_execute`: an
exception becomes a line in the Problems panel and a warning in the status bar. Missing files are
reported with `problem()` and the work goes on with a stand-in.
"""

import functools
import importlib
import sys
import time
import traceback

_PROBLEMS = []  # (time, text)
_MAX = 200


def problem(text: str):
    """Records a problem the user should see (missing file, bad value). Repeated lines are kept once."""
    text = str(text)
    for _, t in _PROBLEMS:
        if t == text:
            return
    _PROBLEMS.append((time.time(), text))
    if len(_PROBLEMS) > _MAX:
        del _PROBLEMS[0 : len(_PROBLEMS) - _MAX]
    print(f"## loco_map_editor: {text}", flush=True)


def problem_lines() -> list:
    return [t for _, t in _PROBLEMS]


def clear_problems():
    _PROBLEMS.clear()


def safe_execute(fn):
    """Decorator for Operator.execute/invoke/modal: exceptions become a reported problem."""

    def handle(self, exc):  # the add-on must never leave a traceback in Blender's face
        tb = traceback.extract_tb(exc.__traceback__)
        where = f"{tb[-1].name}:{tb[-1].lineno}" if tb else "?"
        msg = f"{getattr(self, 'bl_label', type(self).__name__)} failed: {exc} ({where})"
        problem(msg)
        try:
            self.report({"WARNING"}, msg)
        except Exception:
            pass
        return {"CANCELLED"}

    # Blender checks the argument count of execute (2) and invoke/modal (3).
    if fn.__code__.co_argcount == 3:

        @functools.wraps(fn)
        def wrapper3(self, context, event):
            try:
                return fn(self, context, event)
            except Exception as exc:
                return handle(self, exc)

        return wrapper3

    @functools.wraps(fn)
    def wrapper(self, context):
        try:
            return fn(self, context)
        except Exception as exc:
            return handle(self, exc)

    return wrapper


def guarded(fn):
    """Decorator for timers and handlers: log the problem, keep Blender running."""

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except Exception as exc:
            tb = traceback.extract_tb(exc.__traceback__)
            where = f"{tb[-1].name}:{tb[-1].lineno}" if tb else "?"
            problem(f"{fn.__name__}: {exc} ({where})")
            return None

    return wrapper


# Order matters: modules first that others import from.
SUBMODULES = (
    "util",
    "brush_tips",
    "coords",
    "props",
    "wmesh",
    "thumbs",
    "ground_look",
    "real_models",
    "assets_browser",
    "thumb_render",
    "exporter",
    "importer",
    "netsync",
    "live_edit",
    "overlay",
    "place_tool",
    "play",
    "tools_panel",
    "keymap",
    "ui",
)


def reload_addon_modules(package: str = "loco_map_editor"):
    """Re-imports every submodule from disk (after an unregister) so edits apply without restarting."""
    for name in SUBMODULES:
        full = f"{package}.{name}"
        if full in sys.modules:
            importlib.reload(sys.modules[full])
    if package in sys.modules:
        importlib.reload(sys.modules[package])

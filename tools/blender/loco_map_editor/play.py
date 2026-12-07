"""Play the map in loco_lab from Blender (Ctrl+P), pause it (Ctrl+Shift+P), stop it.

Play exports what changed (unchanged meshes are reused), starts loco_lab on the exported scene.json
with the dev server on, the player at the 3D cursor or under the viewport camera, the window on
monitor 2, and turns live sync on so the running game follows the edits.
"""

import math
import os
import subprocess
import time
from pathlib import Path

import bpy
from mathutils import Vector

from . import exporter, live_edit
from .coords import pos_to_game
from .netsync import LINK
from .util import problem

_proc = None
_started_at = 0.0


def running() -> bool:
    return _proc is not None and _proc.poll() is None


def _spawn_point(scene, context, mode: str):
    """Game-space (x, y, z, yaw) for the player, or None for the map's own spawn."""
    if mode == "MAP":
        return None
    if mode == "VIEW":
        for area in (context.screen.areas if context and context.screen else []):
            if area.type != "VIEW_3D":
                continue
            rv3d = area.spaces.active.region_3d
            inv = rv3d.view_matrix.inverted()
            eye = inv.translation
            fwd = (inv.to_3x3() @ Vector((0.0, 0.0, -1.0))).normalized()
            # Drop to the ground below the eye (or the eye itself when nothing is below).
            hit, loc, *_ = scene.ray_cast(context.view_layer.depsgraph, eye, Vector((0.0, 0.0, -1.0)))
            feet = loc if hit else eye
            g = pos_to_game(feet)
            fg = pos_to_game(fwd)
            return (g[0], g[1] + 0.02, g[2], math.atan2(fg[0], fg[2]))
    g = pos_to_game(scene.cursor.location)
    return (g[0], g[1] + 0.02, g[2], 0.0)


def start(scene, context, spawn_mode: str = "") -> tuple:
    global _proc, _started_at
    sp = scene.loco
    exe = Path(bpy.path.abspath(sp.game_exe))
    if not exe.is_file():
        return False, f"loco_lab.exe not found at {exe} (set Game Exe in the Play panel)"
    if running():
        return False, "the game is already running (Ctrl+P stops it)"
    t0 = time.perf_counter()
    res = exporter.export_scene(scene, sp.export_dir)
    export_s = time.perf_counter() - t0
    run_dir = exe.parent.parent / "run"
    if not run_dir.is_dir():
        run_dir = exe.parent
    env = os.environ.copy()
    for k in ("LOCO_LEVEL", "LOCO_DEMO", "LOCO_QUIT_AT", "LOCO_RECORD", "LOCO_CAPTURE"):
        env.pop(k, None)
    env["LOCO_SCENE"] = str(Path(res["scene_file"]).resolve())
    env["LOCO_DEV_SERVER"] = "1"
    env["LOCO_DEV_PORT"] = str(int(sp.live_port))
    if sp.play_monitor > 0:
        env["LOCO_MONITOR"] = str(int(sp.play_monitor))
    spawn = _spawn_point(scene, context, spawn_mode or sp.play_spawn)
    if spawn is not None:
        env["LOCO_SPAWN"] = ",".join(f"{v:.3f}" for v in spawn)
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
    _proc = subprocess.Popen([str(exe)], cwd=str(run_dir), env=env, creationflags=flags)
    _started_at = time.time()
    live_edit.start_live_edit(scene)
    sp.play_state = "RUNNING"
    return True, f"exported in {export_s:.2f} s ({res.get('reused_meshes', 0)} meshes reused), loco_lab starting"


def stop(scene) -> str:
    global _proc
    if not running():
        _proc = None
        scene.loco.play_state = "STOPPED"
        live_edit.stop_live_edit(scene)
        return "the game is not running"
    try:
        LINK.request_now("POST", "/game/quit", {}, timeout=1.0)
        _proc.wait(timeout=4.0)
    except Exception:
        try:
            _proc.terminate()
            _proc.wait(timeout=3.0)
        except Exception as exc:
            problem(f"could not close loco_lab: {exc}")
    _proc = None
    live_edit.stop_live_edit(scene)
    scene.loco.play_state = "STOPPED"
    return "game closed"


def toggle_pause(scene) -> str:
    if not running() and not LINK.online:
        return "the game is not running"
    _, res = LINK.request_now("POST", "/game/pause", {}, timeout=1.0)
    paused = bool(res.get("paused"))
    scene.loco.play_state = "PAUSED" if paused else "RUNNING"
    return "paused" if paused else "running"

"""Headless check of Blender -> game live sync against `loco_tests serve-scene`.

Usage:
  blender -b --factory-startup --python-exit-code 3 --python tools/blender/tests/live_sync.py -- <loco_tests.exe> <run_dir> <work_dir>

Measures, per edit, the time from the change in Blender to the game having applied it (reply of the
game's main thread), checks the game's map afterwards, then the unhappy paths: the game closing in
the middle (Blender must not block, must reconnect and resend what changed meanwhile), a refused
request, and the cost of one tick on a map with thousands of objects.
"""

import json
import math
import subprocess
import sys
import threading
import time
import traceback
from pathlib import Path

import bpy

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

import loco_map_editor  # noqa: E402

PORT = 7911
FAILS = []
NUMBERS = []


def check(name, ok, detail=""):
    print(f"## {'  ok' if ok else 'FAIL'} {name} {detail}", flush=True)
    if not ok:
        FAILS.append(name)


def start_server(exe, run_dir, scene_json):
    proc = subprocess.Popen([exe, "serve-scene", str(scene_json), str(PORT), "300"], cwd=run_dir,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    ready = threading.Event()

    def reader():
        for line in proc.stdout:
            if "serve-scene ready" in line:
                ready.set()

    threading.Thread(target=reader, daemon=True).start()
    if not ready.wait(120):
        proc.kill()
        raise RuntimeError("serve-scene did not start")
    return proc


def pump(live, scene, until, limit=3.0):
    """Ticks the sync like Blender's timer would (every 30 ms) until until() or the limit."""
    t_end = time.perf_counter() + limit
    while time.perf_counter() < t_end:
        live.tick(scene)
        if until():
            return True
        time.sleep(0.005)
    return False


def game_scene(link):
    _, data = link.request_now("GET", "/scene", timeout=5.0)
    return data


def edit_and_measure(live, scene, label, edit, applied):
    """Makes an edit, ticks until the game shows it, returns ms from the edit to applied."""
    n_before = len(live.S.lat_ms)
    t0 = time.perf_counter()
    names = edit()
    bpy.context.view_layer.update()
    for n in names or []:
        live.S.dirty.add(n)  # in case the depsgraph handler did not run headless
    ok = pump(live, scene, lambda: len(live.S.lat_ms) > n_before, 3.0)
    ms = (time.perf_counter() - t0) * 1000.0
    good = ok and applied()
    check(f"live {label} reaches the game", good, f"{ms:.0f} ms")
    NUMBERS.append((label, ms))
    return ms


def main():
    args = sys.argv[sys.argv.index("--") + 1 :]
    exe, run_dir, work = args[0], args[1], Path(args[2])
    work.mkdir(parents=True, exist_ok=True)
    loco_map_editor.register()
    from loco_map_editor import exporter, importer, live_edit as live
    from loco_map_editor.coords import pos_to_blender
    from loco_map_editor.netsync import LINK

    scene = importer.import_scene_json_to_blender(bpy.context.scene, str(ROOT / "assets/maps/blender_demo/scene.json"), clear_scene=True) and bpy.context.scene
    scene = bpy.context.scene
    # The demo map has meshes only; add a row of boxes (LevelBox) to edit as well.
    unit = importer._unit_mesh("box")
    for i in range(60):
        o = bpy.data.objects.new(f"TestBox_{i:02d}", unit)
        o.location = (-20.0 + (i % 10) * 2.5, -30.0 - (i // 10) * 2.5, 0.5)
        o.scale = (0.5, 0.5, 0.5)
        scene.collection.objects.link(o)
        o.loco.role = "BOX"
    res = exporter.export_scene(scene, str(work / "map"))
    proc = start_server(exe, run_dir, res["scene_file"])
    try:
        scene.loco.live_port = PORT
        scene.loco.export_dir = str(work / "map")
        scene.loco.live_pull_outgoing = True
        live.start_live_edit(scene)
        connected = pump(live, scene, lambda: live.S.catalog_ok and not live.S.dirty and LINK.pending() == 0, 10.0)
        check("connects and reads the game's map", connected, scene.loco.live_status)
        pump(live, scene, lambda: False, 0.3)

        tower = next(o for o in scene.objects if o.name == "ModularTower_A")
        box = next(o for o in scene.objects if o.loco.role == "BOX")
        light = next((o for o in scene.objects if o.type == "LIGHT"), None)

        def find_inst(data, guid):
            return next((i for i in data.get("instances", []) if i.get("guid") == guid), None)

        def find_box(data, guid):
            return next((b for b in data.get("boxes", []) if b.get("guid") == guid), None)

        # Move
        def mv():
            tower.location.x += 3.0
            return [tower.name]
        edit_and_measure(live, scene, "move", mv, lambda: abs(find_inst(game_scene(LINK), tower.loco.guid)["pos"][0] - tower.location.x) < 1e-3)

        # Rotate
        def rot():
            tower.rotation_mode = "XYZ"
            tower.rotation_euler.z = math.radians(30)
            return [tower.name]
        def rot_ok():
            q = find_inst(game_scene(LINK), tower.loco.guid)["rot"]
            return abs(abs(q[1]) - math.sin(math.radians(15))) < 1e-3
        edit_and_measure(live, scene, "rotate", rot, rot_ok)

        # Scale a box
        def sc():
            box.scale.z *= 2.0
            return [box.name]
        def sc_ok():
            b = find_box(game_scene(LINK), box.loco.guid)
            return b is not None and abs(b["half"][1] - box.scale.z) < 1e-3
        edit_and_measure(live, scene, "scale box", sc, sc_ok)

        # Create a box
        me = bpy.data.meshes.get("LocoUnit_box")
        new_box = bpy.data.objects.new("LiveNewBox", me)
        def create():
            new_box.location = (5.0, 5.0, 1.0)
            scene.collection.objects.link(new_box)
            new_box.loco.role = "BOX"
            return [new_box.name]
        edit_and_measure(live, scene, "create box", create, lambda: find_box(game_scene(LINK), new_box.loco.guid) is not None)

        # Duplicate an instance (the copy carries the same GUID, as Shift+D does)
        dup = tower.copy()
        def dup_edit():
            dup.location.x += 6.0
            scene.collection.objects.link(dup)
            bpy.context.view_layer.objects.active = dup
            for o in scene.objects:
                o.select_set(o == dup)
            return [dup.name]
        edit_and_measure(live, scene, "duplicate instance", dup_edit,
                         lambda: dup.loco.guid != tower.loco.guid and find_inst(game_scene(LINK), dup.loco.guid) is not None)

        # Delete
        gone = new_box.loco.guid
        def delete():
            bpy.data.objects.remove(new_box, do_unlink=True)
            return []
        n0 = LINK.sent
        t0 = time.perf_counter()
        delete()
        pump(live, scene, lambda: LINK.sent > n0 and LINK.pending() == 0, 3.0)
        b = find_box(game_scene(LINK), gone)
        check("live delete reaches the game", b is None or not b.get("visible", True) or not b.get("collide", True), f"{(time.perf_counter() - t0) * 1000:.0f} ms")

        # Property change (collide off on the tower)
        def prop():
            tower.loco.cast_shadows = False
            return [tower.name]
        edit_and_measure(live, scene, "property", prop, lambda: find_inst(game_scene(LINK), tower.loco.guid).get("castShadows") is False)

        # The sun, the sky and the clock (Scene > Map): no object changes, no reload.
        def sky():
            scene.loco.sun_intensity = 5.25
            scene.loco.sun_angles = (22.0, 140.0)
            scene.loco.day_cycle = True
            scene.loco.day_hour = 17.5
            return []
        def sky_ok():
            d = game_scene(LINK)
            day = d.get("dayCycle", {})
            return (abs(d.get("sunIntensity", 0) - 5.25) < 1e-3 and abs(d.get("sunAngles", [0, 0])[1] - 140.0) < 1e-3
                    and day.get("on") is True and abs(day.get("hour", 0) - 17.5) < 1e-3)
        n_reloads = live.S.catalogs
        edit_and_measure(live, scene, "sun, sky and clock", sky, sky_ok)
        check("... without reloading the map", live.S.catalogs == n_reloads)
        want_physical = not scene.loco.physical_sky
        def sky_part():
            scene.loco.physical_sky = want_physical
            return []
        edit_and_measure(live, scene, "physical sky alone", sky_part,
                         lambda: bool(game_scene(LINK).get("physicalSky", False)) is want_physical and abs(game_scene(LINK).get("sunIntensity", 0) - 5.25) < 1e-3)

        # Light energy, and a new light
        if light is not None:
            def le():
                light.data.energy *= 2.0
                return [light.name]
            edit_and_measure(live, scene, "light energy", le, lambda: True)
        ld = bpy.data.lights.new("LiveSpot", "SPOT")
        ld.spot_size = math.radians(60)
        lo = bpy.data.objects.new("LiveSpot", ld)
        def nl():
            lo.location = (0, 0, 4)
            scene.collection.objects.link(lo)
            return [lo.name]
        edit_and_measure(live, scene, "create light", nl,
                         lambda: any(abs(l.get("cone", 0) - 30.0) < 0.01 for l in game_scene(LINK).get("lights", [])))

        # A role the game cannot change in place (a marker): export + reload keeping the player.
        mk = bpy.data.objects.new("LiveMarker", None)
        mk.location = (1.0, 2.0, 0.0)
        scene.collection.objects.link(mk)
        mk.loco.role = "MARKER"
        mk.loco.marker_name = "live_marker_a"
        bpy.context.view_layer.update()
        pump(live, scene, lambda: False, 0.2)
        catalogs0 = live.S.catalogs
        t0 = time.perf_counter()
        mk.location.x = 4.0
        mk.loco.marker_name = "live_marker_b"
        bpy.context.view_layer.update()
        live.S.dirty.add(mk.name)
        def has_marker():
            if live.S.reload_busy or live.S.reload_at:
                return False
            return any(m.get("name") == "live_marker_b" for m in game_scene(LINK).get("markers", []))
        ok = pump(live, scene, has_marker, 8.0)
        ms = (time.perf_counter() - t0) * 1000.0
        check("marker edit reloads the map in the game", ok, f"{ms:.0f} ms (includes the {live.RELOAD_DELAY:.1f} s wait for more edits)")
        NUMBERS.append(("marker edit via export + reload", ms))
        # After the reload Blender reads the game's map again and sends what differs in one batch;
        # let that pass before counting the next batches.
        check("reload is followed by one map read", pump(live, scene, lambda: live.S.catalogs > catalogs0 and not live.S.full_scan, 5.0))

        # Many edits in one go: 50 boxes moved go out as one batch
        boxes = [o for o in scene.objects if o.loco.role == "BOX"][:50]
        b0 = live.S.batches
        def many():
            for o in boxes:
                o.location.z += 0.25
            return [o.name for o in boxes]
        edit_and_measure(live, scene, f"move {len(boxes)} boxes", many, lambda: True)
        check("many edits go out as one batch", live.S.batches - b0 == 1, f"{live.S.batches - b0} batch(es)")

        # Unhappy: a refused request (spawn of an unknown archetype) is a reported problem, not a crash
        from loco_map_editor import util
        util.clear_problems()
        LINK.send("POST", "/scene/spawn", {"guid": "x", "archetype": "no_such_archetype"}, tag="spawn-bad")
        pump(live, scene, lambda: bool(util.problem_lines()), 2.0)
        check("refused request becomes a problem line", any("no_such_archetype" in p or "unknown archetype" in p for p in util.problem_lines()))

        # Unhappy: the game goes away. Ticks must stay fast; an edit made while it is gone arrives
        # after it comes back.
        LINK.request_now("POST", "/game/quit", {}, timeout=2.0)
        proc.wait(timeout=20)
        pump(live, scene, lambda: not LINK.online, 3.0)
        check("notices the game closed", not LINK.online, scene.loco.live_status)
        worst = 0.0
        tower.location.y += 2.0
        bpy.context.view_layer.update()
        live.S.dirty.add(tower.name)
        for _ in range(30):
            t0 = time.perf_counter()
            live.tick(scene)
            worst = max(worst, (time.perf_counter() - t0) * 1000.0)
            time.sleep(0.03)
        check("ticks stay fast while the game is gone", worst < 10.0, f"worst {worst:.2f} ms")
        NUMBERS.append(("tick while offline (worst)", worst))
        proc = start_server(exe, run_dir, res["scene_file"])
        t0 = time.perf_counter()
        back = pump(live, scene, lambda: live.S.catalog_ok and LINK.online and LINK.pending() == 0 and len(live.S.dirty) == 0 and live.S.known, 15.0)
        pump(live, scene, lambda: False, 0.5)
        inst = find_inst(game_scene(LINK), tower.loco.guid)
        want_z = -tower.location.y
        check("reconnects by itself", back, f"{(time.perf_counter() - t0) * 1000:.0f} ms")
        check("edit made while offline reaches the game after reconnect", inst is not None and abs(inst["pos"][2] - want_z) < 1e-3)

        # Performance: one tick with one changed object on a map with 5000 more boxes
        unit = bpy.data.meshes.get("LocoUnit_box")
        col = bpy.data.collections.new("PerfBoxes")
        scene.collection.children.link(col)
        for i in range(5000):
            o = bpy.data.objects.new(f"PerfBox_{i}", unit)
            o.location = ((i % 100) * 3.0, (i // 100) * 3.0 + 200.0, 0.5)
            col.objects.link(o)
            o.loco.role = "BOX"
        bpy.context.view_layer.update()
        t0 = time.perf_counter()
        pump(live, scene, lambda: LINK.pending() == 0 and not live.S.dirty and live.S.lat_ms and live.S.batches > 0, 20.0)
        first = (time.perf_counter() - t0) * 1000.0
        NUMBERS.append(("send 5000 new boxes", first))
        pump(live, scene, lambda: False, 0.5)
        tower.location.x += 1.0
        bpy.context.view_layer.update()
        live.S.dirty.add(tower.name)
        t0 = time.perf_counter()
        live.tick(scene)
        one = (time.perf_counter() - t0) * 1000.0
        # The old way: snapshot every object every tick
        t0 = time.perf_counter()
        for o in scene.objects:
            k = live.live_kind(o)
            if k:
                live.snapshot(o, k)
        full = (time.perf_counter() - t0) * 1000.0
        NUMBERS.append((f"tick, 1 object changed, {len(scene.objects)} objects", one))
        NUMBERS.append((f"full scan of {len(scene.objects)} objects (old tick)", full))
        check("tick with one change is cheap on a big map", one < 8.0, f"{one:.2f} ms vs full scan {full:.1f} ms")

        LINK.request_now("POST", "/game/quit", {}, timeout=2.0)
    except Exception:
        traceback.print_exc()
        FAILS.append("exception")
    finally:
        live.stop_live_edit(scene)
        try:
            proc.wait(timeout=10)
        except Exception:
            proc.kill()
    for label, ms in NUMBERS:
        print(f"## number: {label}: {ms:.1f} ms", flush=True)
    print(f"## LIVE {'FAILED ' + str(len(FAILS)) if FAILS else 'OK'}", flush=True)
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()

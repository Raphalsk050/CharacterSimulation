"""Headless check of the add-on's editing features: Unity keymap, placement with real models,
painting, layers, debug lines, LOD chain, play errors and missing files.

Usage: blender -b --factory-startup --python-exit-code 3 --python tools/blender/tests/ui_ops.py -- <work_dir>
"""

import json
import math
import random
import shutil
import sys
import time
import traceback
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

import loco_map_editor  # noqa: E402

FAILS = []


def check(name, ok, detail=""):
    print(f"## {'  ok' if ok else 'FAIL'} {name} {detail}", flush=True)
    if not ok:
        FAILS.append(name)


def item_by(scene, pred):
    for i, it in enumerate(scene.loco_assets):
        if pred(it):
            return i, it
    return -1, None


def main():
    work = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    loco_map_editor.register()
    from loco_map_editor import asset_library, assets_browser, editor_layout, exporter, importer, keymap, overlay, place_tool, play, tools_panel, util

    scene = bpy.context.scene
    ctx = bpy.context

    # ---------------- keymap
    n = keymap.apply_keymap()
    items = keymap.keymap_items()
    have = {(i[2], i[3], i[4], i[5], i[6]) for i in items}
    want = {
        "Q hand": ("Q", "PRESS", False, False, False), "W move": ("W", "PRESS", False, False, False),
        "E rotate": ("E", "PRESS", False, False, False), "R scale": ("R", "PRESS", False, False, False),
        "T rect": ("T", "PRESS", False, False, False), "F frame": ("F", "PRESS", False, False, False),
        "Ctrl+D duplicate": ("D", "PRESS", True, False, False), "Delete": ("DEL", "PRESS", False, False, False),
        "Ctrl+Shift+F align": ("F", "PRESS", True, True, False), "V hold": ("V", "PRESS", False, False, False),
        "V release": ("V", "RELEASE", False, False, False), "Alt+LMB orbit": ("LEFTMOUSE", "PRESS", False, False, True),
        "RMB fly": ("RIGHTMOUSE", "PRESS", False, False, False), "Ctrl+P play": ("P", "PRESS", True, False, False),
        "Ctrl+Shift+P pause": ("P", "PRESS", True, True, False), "P place tool": ("P", "PRESS", False, False, False),
    }
    if n == 0:
        check("keymap registers (no key configuration in background mode)", True, "skipped")
    else:
        for label, key in want.items():
            check(f"keymap has {label}", key in have)
        keymap._enabled = False
        off = keymap.apply_keymap()
        check("Unity keys off removes every binding", off == 0 and not keymap.keymap_items())
        keymap._enabled = True
        check("Unity keys on again", keymap.apply_keymap() == len(keymap.BINDINGS))

    # ---------------- vertex snap hold restores the user's settings
    ts = scene.tool_settings
    ts.use_snap = False
    ts.snap_elements = {"INCREMENT"}
    keymap.set_vertex_snap(ts, True)
    on = ts.use_snap and ts.snap_elements == {"VERTEX"}
    keymap.set_vertex_snap(ts, True)  # a repeated press keeps the first saved state
    keymap.set_vertex_snap(ts, False)
    check("V hold snaps to vertices and gives the settings back", on and not ts.use_snap and ts.snap_elements == {"INCREMENT"})

    # ---------------- ground for placement tests
    bpy.ops.mesh.primitive_plane_add(size=60.0, location=(0, 0, 0))
    ground = ctx.active_object
    ground.name = "Ground"
    ground.loco.role = "BOX"
    bpy.ops.mesh.primitive_cube_add(size=2.0, location=(10, 0, 1))
    block = ctx.active_object
    block.name = "Block"
    block.loco.role = "BOX"
    bpy.context.view_layer.update()

    # ---------------- catalog and placing every kind with real models
    count = assets_browser.scan_project_assets(scene, build_thumbs=False)
    check("asset catalog scanned", count > 30, f"{count} assets")
    kinds = {}
    for it in scene.loco_assets:
        kinds.setdefault(it.kind, it)
    rng = random.Random(7)
    real_prefix = {"vehicle": "LocoCarReal_", "npc": "LocoYBotReal", "nature": "LocoPlantReal_"}
    for kind in ("prop", "weapon", "vehicle", "nature", "npc", "light", "gameplay", "primitive", "wmesh"):
        it = kinds.get(kind)
        if it is None:
            check(f"catalog has a {kind}", False)
            continue
        idx = list(scene.loco_assets).index(it)
        scene.loco.asset_index = idx
        before = len(scene.objects)
        obj = place_tool.place_at(ctx, it, Vector((rng.uniform(-20, 20), rng.uniform(-20, -5), 0.0)), Vector((0, 0, 1)), rng)
        ok = obj is not None and len(scene.objects) > before
        detail = f"{it.label}: {obj.loco.role if obj else '-'}"
        if ok and kind in real_prefix:
            mname = obj.data.name if obj.type == "MESH" else ""
            ok = mname.startswith(real_prefix[kind]) and len(obj.data.polygons) > 200
            detail += f", mesh {mname} {len(obj.data.polygons) if obj.type == 'MESH' else 0} tris"
        if ok and kind in ("prop", "weapon", "vehicle", "npc", "primitive", "wmesh") and obj.type == "MESH":
            bpy.context.view_layer.update()
            bottom = min((obj.matrix_world @ Vector(c)).z for c in obj.bound_box)
            ok = abs(bottom) < 0.02
            detail += f", bottom z {bottom:.3f}"
        check(f"place {kind}", ok, detail)

    # duffel bag, gold and cash are in the catalog
    for aid in ("loot_bag", "gold_bar", "cash"):
        i, it = item_by(scene, lambda x, a=aid: x.asset_id == a)
        check(f"catalog has {aid}", it is not None)

    # ---------------- grid snap, random turn, paint sharing one mesh
    i, tree = item_by(scene, lambda x: x.kind == "nature")
    scene.loco.place_grid = 1.0
    o = place_tool.place_at(ctx, tree, Vector((3.4, 7.6, 0.0)), Vector((0, 0, 1)), rng)
    check("grid step snaps the placed position", o is not None and abs(o.location.x - 3.0) < 1e-4 and abs(o.location.y - 8.0) < 1e-4, f"{tuple(round(v, 3) for v in o.location)}")
    scene.loco.place_grid = 0.0
    scene.loco.place_random_yaw = True
    scene.loco.paint_count = 25
    scene.loco.paint_radius = 4.0
    painted = place_tool.paint_at(ctx, tree, Vector((-15.0, 15.0, 0.0)), Vector((0, 0, 1)), rng)
    meshes = {p.data.name for p in painted}
    inside = all((Vector((p.location.x, p.location.y, 0)) - Vector((-15, 15, 0))).length <= 4.0 + 1e-3 for p in painted)
    yaws = {round(p.rotation_quaternion.to_euler().z, 2) for p in painted}
    check("paint makes 25 copies in the radius", len(painted) == 25 and inside)
    check("painted copies share one mesh", len(meshes) == 1, f"{meshes}")
    check("random turn varies", len(yaws) > 20)
    scene.loco.place_random_yaw = False

    # ---------------- drop to ground
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(10, 0, 9))
    c = ctx.active_object
    c.loco.role = "BOX"
    bpy.context.view_layer.update()
    place_tool.drop_to_ground(ctx, [c])
    bpy.context.view_layer.update()
    check("drop to ground rests on what is below (the block)", abs(c.location.z - 2.5) < 1e-3, f"z {c.location.z:.3f}")

    # ---------------- align with view
    view = Matrix.LocRotScale(Vector((1, 2, 3)), Quaternion((0, 0, 1), 0.5), None)
    keymap.align_objects_to_view([c], view)
    check("align with view takes the view's place and rotation", (c.matrix_world.translation - Vector((1, 2, 3))).length < 1e-4)

    # ---------------- duplicate in place and delete
    bpy.ops.object.select_all(action="DESELECT")
    block.select_set(True)
    ctx.view_layer.objects.active = block
    g0 = block.loco.guid or "x"
    n0 = len(scene.objects)
    r = bpy.ops.loco.duplicate_in_place()
    dup = ctx.active_object
    check("Ctrl+D duplicates in place with its own GUID", r == {"FINISHED"} and len(scene.objects) == n0 + 1 and dup.loco.guid != g0 and (dup.location - block.location).length < 1e-6)
    r = bpy.ops.loco.delete_now()
    check("Delete removes without asking", r == {"FINISHED"} and len(scene.objects) == n0)

    # ---------------- layers and viewport detail
    groups = {g[0]: tools_panel.objects_in_group(scene, g[1]) for g in tools_panel.ROLE_GROUPS}
    plants = groups["Plants"]
    for o in plants:
        o.hide_set(True)
    check("layer hide hides every plant", plants and all(o.hide_get() for o in plants), f"{len(plants)} plants")
    for o in plants:
        o.hide_set(False)
    n = tools_panel.set_viewport_detail(scene, "LIGHT")
    heavy = [o for o in scene.objects if o.type == "MESH" and o.data.name.startswith(tools_panel.HEAVY_PREFIXES)]
    check("light viewport draws heavy models as boxes", n == len(heavy) and all(o.display_type == "BOUNDS" for o in heavy), f"{n} models")
    tools_panel.set_viewport_detail(scene, "FULL")

    # ---------------- debug lines
    scene.loco.show_collision = True
    scene.loco.show_spawns = True
    lines = overlay.build_lines(scene)
    check("collision lines for colliding boxes", len(lines["collision"]) >= 24 * 2, f"{len(lines['collision']) // 2} segments")
    check("spawn facing arrows", len(lines["spawn"]) >= 6, f"{len(lines['spawn']) // 2} segments")
    overlay.NAV["cells"] = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    overlay.NAV["cover"] = [{"pos": [0, 0, 0], "wall": [1, 0, 0], "height": 1.2}]
    scene.loco.show_nav = True
    lines = overlay.build_lines(scene)
    check("navmesh and cover lines from game data", len(lines["nav"]) == 8 and len(lines["cover"]) == 4)

    # ---------------- LOD chain export
    bpy.ops.mesh.primitive_uv_sphere_add(radius=1.0, location=(0, -25, 1))
    sph = ctx.active_object
    sph.name = "LodSphere"
    sph.loco.role = "INSTANCE"
    made = tools_panel.make_lod_chain(ctx, sph)
    res = exporter.export_scene(scene, str(work / "lod"))
    data = json.loads(Path(res["scene_file"]).read_text())
    arch = next((a for a in data["archetypes"] if a["id"] == exporter._archetype_key(sph)), None)
    levels = [l["level"] for l in arch["lods"]] if arch else []
    check("LOD chain exports HD, LOD, SLOD1", levels == ["HD", "LOD", "SLOD1"], f"{levels}")
    tri = [json.loads((work / "lod" / l["mesh"]).with_suffix(".json").read_text()) and (work / "lod" / l["mesh"]).stat().st_size for l in arch["lods"]] if arch else []
    check("each LOD is smaller than the one before", len(tri) == 3 and tri[0] > tri[1] > tri[2], f"{tri}")
    res2 = exporter.export_scene(scene, str(work / "lod"))
    check("second export reuses unchanged meshes, LOD chain too", res2.get("reused_meshes", 0) == res2.get("archetypes", -1), f"{res2.get('reused_meshes')} of {res2.get('archetypes')} reused")
    made[0].modifiers["LocoLODDecimate"].ratio = 0.5
    res3 = exporter.export_scene(scene, str(work / "lod"))
    check("changing a LOD's decimate re-exports that chain only", res3.get("reused_meshes", 0) == res3.get("archetypes", 0) - 1, f"{res3.get('reused_meshes')} of {res3.get('archetypes')} reused")

    # ---------------- play without a game exe: an error message, no exception
    scene.loco.game_exe = str(work / "no_such_loco_lab.exe")
    ok, msg = play.start(scene, ctx)
    check("play with a missing exe reports it", not ok and "not found" in msg, msg)
    scene.cursor.location = (2.0, -3.0, 0.5)
    sp_ = play._spawn_point(scene, ctx, "CURSOR")
    check("play spawn at the 3D cursor in game axes", sp_ is not None and abs(sp_[0] - 2.0) < 1e-4 and abs(sp_[2] - 3.0) < 1e-4 and abs(sp_[1] - 0.52) < 1e-4, f"{sp_}")
    check("play spawn MAP leaves the map's own", play._spawn_point(scene, ctx, "MAP") is None)

    # ---------------- importing over the scene empties it in place, the session stays as it was
    # (it used to reload factory settings: add-ons off, keymap and preferences gone, timers dead)
    def sentinel():
        return 60.0

    bpy.app.timers.register(sentinel, first_interval=60.0)
    keys_before = len(keymap.keymap_items())
    bpy.context.preferences.view.ui_scale = 1.25
    other = bpy.data.scenes.new("Other")
    keep_obj = bpy.data.objects.new("KeptInOther", None)
    other.collection.objects.link(keep_obj)
    bpy.context.scene.collection.objects.link(keep_obj)
    scene_before = bpy.context.scene.name
    importer.import_scene_json_to_blender(bpy.context.scene, str(ROOT / "assets/maps/blender_demo/scene.json"), clear_scene=True)
    check("import keeps timers running", bpy.app.timers.is_registered(sentinel))
    check("import keeps the Unity keymap", len(keymap.keymap_items()) == keys_before and keys_before > 0, f"{len(keymap.keymap_items())} of {keys_before}")
    check("import keeps preferences", abs(bpy.context.preferences.view.ui_scale - 1.25) < 1e-6)
    check("import keeps the scene and the add-on's data on it", bpy.context.scene.name == scene_before and hasattr(bpy.context.scene, "loco"))
    check("import leaves other scenes' objects", "KeptInOther" in other.objects and "KeptInOther" not in bpy.context.scene.objects)
    check("import replaced the scene's contents", "Car_00_sports" in bpy.context.scene.objects and "Block" not in bpy.context.scene.objects)
    bpy.app.timers.unregister(sentinel)
    bpy.context.preferences.view.ui_scale = 1.0
    bpy.data.scenes.remove(other)

    # ---------------- missing files are problems, not exceptions
    util.clear_problems()
    broken = work / "broken"
    broken.mkdir()
    (broken / "scene.json").write_text(json.dumps({
        "name": "broken", "archetypes": [{"id": "gone", "boundsMin": [-1, 0, -1], "boundsMax": [1, 2, 1], "lods": [{"level": "HD", "mesh": "meshes/gone_hd.wmesh"}], "collider": {"kind": "mesh", "mesh": "@hd"}}],
        "instances": [{"guid": "g1", "name": "Gone", "archetype": "gone", "pos": [0, 0, 0]}, {"guid": "g2", "name": "Orphan", "archetype": "nope", "pos": [1, 0, 0]}],
    }))
    st = importer.import_scene_json_to_blender(bpy.context.scene, str(broken / "scene.json"), clear_scene=True)
    probs = util.problem_lines()
    gone = bpy.context.scene.objects.get("Gone")
    check("missing mesh file: stand-in box and a problem line", gone is not None and any("mesh file missing" in p for p in probs), f"{len(probs)} problems")
    check("unknown archetype: skipped with a problem line", any("'nope'" in p for p in probs))
    res = exporter.export_scene(bpy.context.scene, str(work / "broken_out"))
    out = json.loads(Path(res["scene_file"]).read_text())
    keep = next((a for a in out["archetypes"] if a["id"] == "gone"), None)
    check("export keeps pointing at the missing mesh (nothing lost)", keep is not None and keep["lods"][0]["mesh"] == "meshes/gone_hd.wmesh")
    try:
        importer.import_scene_json_to_blender(bpy.context.scene, str(work / "nothing_here.json"))
        check("import of a missing file raises a clear error", False)
    except FileNotFoundError as exc:
        check("import of a missing file raises a clear error", "not found" in str(exc), str(exc)[:80])
    (broken / "bad.json").write_text("{ not json")
    try:
        importer.import_scene_json_to_blender(bpy.context.scene, str(broken / "bad.json"))
        check("import of broken JSON says where", False)
    except ValueError as exc:
        check("import of broken JSON says where", "line" in str(exc), str(exc)[:80])

    # ---------------- the Project area: game assets as a Blender asset library
    lib_dir = work / "asset_lib"
    if len(bpy.context.scene.loco_assets) == 0:
        assets_browser.scan_project_assets(bpy.context.scene, build_thumbs=False)
    n_items = len(bpy.context.scene.loco_assets)
    t0 = time.perf_counter()
    res = asset_library.build_library(bpy.context.scene, out_dir=lib_dir)
    built_s = time.perf_counter() - t0
    check("asset library written with every catalog entry", res.get("written") and res["assets"] == n_items and n_items > 100, f"{res.get('assets')} of {n_items}, {built_s:.2f} s")
    cats = (lib_dir / "blender_assets.cats.txt").read_text(encoding="utf-8")
    check("asset catalogs file lists the categories", all(f":{c}:" in cats for c in ("Props", "Vehicles", "Nature", "Weapons")), f"{cats.count(chr(10))} lines")
    again = asset_library.build_library(bpy.context.scene, out_dir=lib_dir)
    check("asset library not written again when nothing changed", again.get("written") is False)
    sample = bpy.context.scene.loco_assets[0]
    check("asset id survives the description", asset_library.asset_id_of(asset_library.describe(sample)) == sample.asset_id, sample.asset_id)
    check("no id in a foreign description", asset_library.asset_id_of("a chair (from somewhere)") is None)
    blend = lib_dir / asset_library.LIB_FILE
    with bpy.data.libraries.load(str(blend), assets_only=True) as (src, dst):
        names = list(src.objects)
    check("library .blend holds one asset per entry", len(names) == n_items, f"{len(names)}")
    lib_ids = {}
    with bpy.data.libraries.load(str(blend), assets_only=True) as (src, dst):
        dst.objects = names[:5]
    for o in dst.objects:
        lib_ids[o.name] = o.get("loco_asset_id")
        bpy.data.objects.remove(o)
    check("library assets carry their catalog id", all(lib_ids.values()) and len(lib_ids) == 5, f"{list(lib_ids.values())[:2]}")

    # ---------------- dropping an asset from the Project area makes the real thing
    drop_item = next(it for it in bpy.context.scene.loco_assets if it.category == "VEHICLES")
    with bpy.data.libraries.load(str(blend), assets_only=True) as (src, dst):
        dst.objects = [drop_item.label]
    dropped = dst.objects[0]
    target = bpy.data.collections.new("DropHere")
    bpy.context.scene.collection.children.link(target)
    target.objects.link(dropped)
    dropped.location = (7.0, -3.0, 0.0)
    dropped.rotation_euler = (0.0, 0.0, 0.6)
    bpy.context.view_layer.update()
    if not asset_library._pending:
        asset_library.on_depsgraph(bpy.context.scene, None)
    check("dropped asset waits for the timer (no removal in the depsgraph handler)", dropped.name in asset_library._pending and dropped.name in bpy.data.objects)
    before = set(bpy.data.objects.keys())
    asset_library.convert_pending()
    bpy.context.view_layer.update()
    made = [bpy.data.objects[n] for n in set(bpy.data.objects.keys()) - before]
    real = made[0] if made else None
    check("dropped empty is gone", not any(o.get("loco_asset_id") == drop_item.asset_id and o.type == "EMPTY" for o in bpy.context.scene.objects))
    check("dropped asset becomes the real object", real is not None and real.loco.role == "CAR_SPAWN", f"{real.name if real else None} {real.loco.role if real else ''}")
    check("dropped asset lands where it was dropped", real is not None and abs(real.location.x - 7.0) < 1e-3 and abs(real.location.y + 3.0) < 1e-3)
    check("dropped asset keeps the drop turn", real is not None and abs(real.matrix_world.to_euler().z - 0.6) < 1e-3, f"{real.matrix_world.to_euler().z if real else None:.3f}")
    check("dropped asset goes to the drop collection, selected", real is not None and real.name in target.objects and real.select_get())
    util.clear_problems()
    ghost = bpy.data.objects.new("Ghost", None)
    ghost["loco_asset_id"] = "no.such.asset"
    bpy.context.scene.collection.objects.link(ghost)
    asset_library.on_depsgraph(bpy.context.scene, None)
    asset_library.convert_pending()
    check("dropped asset missing from the catalog: problem line, empty kept", ghost.name in bpy.data.objects and ghost.get("loco_converted") and any("no.such.asset" in p for p in util.problem_lines()))
    asset_library.on_depsgraph(bpy.context.scene, None)
    check("a marked empty is not queued again", ghost.name not in asset_library._pending)
    bpy.data.objects.remove(ghost)

    # ---------------- Place / Paint tool picks the Project area's asset, else the sidebar grid's
    idx = next(i for i, it in enumerate(bpy.context.scene.loco_assets) if it.category == "PROPS")
    bpy.context.scene.loco.asset_index = idx
    picked = asset_library.picked_item(bpy.context)
    check("place tool without a Project area uses the grid pick", picked is not None and picked.asset_id == bpy.context.scene.loco_assets[idx].asset_id)
    check("place tool header names that asset", place_tool.picked_label(bpy.context) == bpy.context.scene.loco_assets[idx].label)
    bpy.context.scene.loco.asset_index = len(bpy.context.scene.loco_assets) + 5
    check("place tool with nothing picked places nothing", asset_library.picked_item(bpy.context) is None and place_tool.picked_label(bpy.context) == "")

    # ---------------- Inspector: Blender's object/scene panels hidden only in the LocoLab workspace
    patched = editor_layout._patched
    names_p = {getattr(c, "bl_idname", c.__name__) for c in patched}
    check("Blender's object and scene panels are wrapped", {"OBJECT_PT_transform", "OBJECT_PT_relations", "SCENE_PT_unit"} <= names_p, f"{len(patched)} panels")
    check("child panels go with their parent", "OBJECT_PT_delta_transform" in names_p and bpy.types.OBJECT_PT_delta_transform.is_registered)
    check("the object name row stays", "OBJECT_PT_context_object" not in names_p and not any(n.startswith("LOCO_") for n in names_p))
    from types import SimpleNamespace as NS
    tr = bpy.types.OBJECT_PT_transform
    check("hidden in the LocoLab workspace", tr.poll(NS(workspace=NS(name="LocoLab"), object=None)) is False)
    check("shown in any other workspace", tr.poll(NS(workspace=NS(name="Layout"), object=bpy.context.object)) is True)
    editor_layout.restore_blender_panels()
    check("add-on off: panels back as they were", not editor_layout._patched and bpy.types.OBJECT_PT_transform.is_registered and bpy.types.OBJECT_PT_delta_transform.is_registered
          and "poll" not in bpy.types.OBJECT_PT_transform.__dict__)
    editor_layout.hide_blender_panels()
    check("panels wrapped again", len(editor_layout._patched) == len(patched) and len(patched) > 10)
    check("layout template ships with the add-on", editor_layout.TEMPLATE.is_file())
    with bpy.data.libraries.load(str(editor_layout.TEMPLATE)) as (src, dst):
        check("layout template holds the LocoLab workspace", editor_layout.WS_NAME in list(src.workspaces), f"{list(src.workspaces)}")
    check("open after import does nothing headless", editor_layout.open_after_import(bpy.context) is None)

    # ---------------- Zone and Water fields in the Inspector go to scene.json, untouched keys stay out
    sc = bpy.context.scene
    by_id = {it.asset_id: it for it in sc.loco_assets}
    zone = assets_browser.place_asset(bpy.context, by_id["zone"])
    water = assets_browser.place_asset(bpy.context, by_id["vfx_water"])
    check("Add > Lighting / Fog Zone makes a zone with a GUID", zone is not None and zone.loco.role == "ZONE" and zone.loco.guid)
    check("zone fields show the game's defaults", abs(zone.loco.zone_fog_far - 600.0) < 1e-6 and zone.loco.zone_sky_physical and zone.loco.extra_json in ("", "{}"))
    zone.loco.zone_fog_density = 0.03
    zone.loco.zone_probe_spacing = (2.0, 1.5, 2.0)
    zone.loco.zone_sky_physical = False
    water.loco.water_chop = 2.5
    water.loco.water_current = (1.0, -0.5)
    water.loco.water_tint = (0.2, 0.3, 0.4)
    water.loco.water_drawn = False
    bpy.context.view_layer.objects.active = zone
    r = bpy.ops.loco.fit_probe_box()
    res = exporter.export_scene(sc, str(work / "fields_out"))
    out = json.loads(Path(res["scene_file"]).read_text())
    zj = next((z for z in out["zones"] if z["name"] == zone.loco.zone_name), None)
    wj = out["water"][-1] if out.get("water") else None
    check("zone fog, probe spacing and sky reach scene.json", zj is not None and abs(zj.get("fogDensity", 0) - 0.03) < 1e-6
          and zj.get("probeSpacing") == [2.0, 1.5, 2.0] and zj.get("skyPhysical") is False, str({k: zj[k] for k in ("fogDensity", "probeSpacing", "skyPhysical") if zj and k in zj}))
    check("zone keys never edited stay out (game default)", zj is not None and "fogFar" not in zj and "haze" not in zj)
    check("Fit Probe Box sets the probe box to the zone's box", r == {"FINISHED"} and zj is not None
          and all(abs(a - b) < 1e-3 for a, b in zip(zj.get("probeMin", []) + zj.get("probeMax", []), zj["min"] + zj["max"])) and len(zj.get("probeMin", [])) == 3)
    check("water chop, current, tint, drawn reach scene.json", wj is not None and abs(wj.get("chop", 0) - 2.5) < 1e-6 and wj.get("current") == [1.0, -0.5]
          and wj.get("drawn") is False and all(abs(a - b) < 1e-6 for a, b in zip(wj.get("tint", []), (0.2, 0.3, 0.4))), str(wj)[:120])
    check("water keys never edited stay out", wj is not None and "clarity" not in wj and "density" not in wj)
    water.loco.extra_json = "{ broken"
    check("broken extra JSON reads as defaults, no exception", abs(water.loco.water_clarity - 18.0) < 1e-6)
    water.loco.water_clarity = 9.0
    check("editing a field over broken extra JSON writes valid JSON", json.loads(water.loco.extra_json).get("clarity") == 9.0)
    bpy.context.view_layer.objects.active = water
    check("Fit Probe Box only for zones", bpy.ops.loco.fit_probe_box.poll() is False)
    for o in (zone, water):
        bpy.data.objects.remove(o, do_unlink=True)

    # ---------------- operators never raise into Blender
    r = bpy.ops.loco.import_scene("EXEC_DEFAULT", filepath=str(work / "nothing_here.json"))
    check("import operator on a missing file is CANCELLED with a problem", r == {"CANCELLED"} and any("Import" in p for p in util.problem_lines()))

    print(f"## UI {'FAILED ' + str(len(FAILS)) if FAILS else 'OK'}", flush=True)
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception:
        traceback.print_exc()
        print("## UI FAILED (exception)", flush=True)
        sys.exit(1)

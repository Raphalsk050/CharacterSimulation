"""LocoLab panels for layers, placement, debug drawing, engine tools and shortcuts.

Engine tools run the game's own programs: the light bake runs loco_lab on the exported map with
LOCO_BAKE_QUALITY (no window input, closes itself) and leaves the bake in the game's cache; the
navmesh and cover points come from the running game (GET /debug/nav), built by the same code the
police use.
"""

import os
import subprocess
import threading
import time
from pathlib import Path

import bpy

from . import exporter, keymap, overlay
from .netsync import LINK
from .util import problem, safe_execute

ROLE_GROUPS = [
    ("Geometry", ("INSTANCE",), "MESH_DATA"),
    ("Boxes", ("BOX",), "MESH_CUBE"),
    ("Lights", ("__LIGHT__",), "LIGHT"),
    ("Props & Weapons", ("PROP_SPAWN",), "PACKAGE"),
    ("NPCs", ("NPC_SPAWN",), "OUTLINER_OB_ARMATURE"),
    ("Cars", ("CAR_SPAWN",), "AUTO"),
    ("Plants", ("PLANT", "FOLIAGE"), "OUTLINER_OB_CURVES"),
    ("Terrain", ("TERRAIN",), "MESH_GRID"),
    ("Volumes", ("ZONE", "ROOM", "WATER", "CLOUD", "OCCLUDER"), "MOD_WIREFRAME"),
    ("Gameplay", ("PLAYER_SPAWN", "MARKER", "LABEL", "TELEPORT_PAD", "FIXTURE", "DECAL", "PANEL", "PORTAL"), "EMPTY_ARROWS"),
    ("Colliders", ("COLLIDER",), "MOD_PHYSICS"),
]


def objects_in_group(scene, roles):
    if roles == ("__LIGHT__",):
        return [o for o in scene.objects if o.type == "LIGHT"]
    return [o for o in scene.objects if o.type != "LIGHT" and o.loco.role in roles]


class LOCO_OT_layer_visibility(bpy.types.Operator):
    bl_idname = "loco.layer_visibility"
    bl_label = "Show/Hide Layer"
    bl_description = "Show or hide every object of this kind in the viewport"

    group: bpy.props.StringProperty()

    @safe_execute
    def execute(self, context):
        roles = next(g[1] for g in ROLE_GROUPS if g[0] == self.group)
        objs = objects_in_group(context.scene, roles)
        hide = any(not o.hide_get() for o in objs)
        for o in objs:
            o.hide_set(hide)
        return {"FINISHED"}


class LOCO_OT_layer_select(bpy.types.Operator):
    bl_idname = "loco.layer_select"
    bl_label = "Select Layer"
    bl_description = "Select every visible object of this kind"

    group: bpy.props.StringProperty()

    @safe_execute
    def execute(self, context):
        roles = next(g[1] for g in ROLE_GROUPS if g[0] == self.group)
        for o in context.selected_objects:
            o.select_set(False)
        objs = [o for o in objects_in_group(context.scene, roles) if o.visible_get()]
        for o in objs:
            o.select_set(True)
        if objs:
            context.view_layer.objects.active = objs[0]
        return {"FINISHED"}


class LOCO_OT_viewport_detail(bpy.types.Operator):
    bl_idname = "loco.viewport_detail"
    bl_label = "Viewport Detail"
    bl_description = "LIGHT draws the heavy real models (cars, people, plants) as boxes so big maps stay smooth; FULL draws them whole"

    mode: bpy.props.EnumProperty(items=[("LIGHT", "Light", ""), ("FULL", "Full", "")], default="LIGHT")

    @safe_execute
    def execute(self, context):
        n = set_viewport_detail(context.scene, self.mode)
        self.report({"INFO"}, f"{n} heavy models drawn {'as boxes' if self.mode == 'LIGHT' else 'whole'}")
        return {"FINISHED"}


HEAVY_PREFIXES = ("LocoCarReal_", "LocoYBotReal", "LocoPlantReal_")


def set_viewport_detail(scene, mode) -> int:
    n = 0
    for o in scene.objects:
        if o.type == "MESH" and o.data is not None and o.data.name.startswith(HEAVY_PREFIXES):
            o.display_type = "BOUNDS" if mode == "LIGHT" else "TEXTURED"
            n += 1
    scene.loco.viewport_detail = mode
    return n


class LOCO_OT_auto_lod(bpy.types.Operator):
    bl_idname = "loco.auto_lod"
    bl_label = "Make LOD Chain"
    bl_description = "For each selected HD mesh: LOD (35 %) and SLOD1 (10 %) children, decimated, with distances"
    bl_options = {"REGISTER", "UNDO"}

    @safe_execute
    def execute(self, context):
        made = 0
        for src in [o for o in context.selected_objects if o.type == "MESH" and o.loco.role == "INSTANCE" and o.loco.lod_level == "HD"]:
            made += len(make_lod_chain(context, src))
        self.report({"INFO"}, f"Made {made} LOD meshes")
        return {"FINISHED"}


def make_lod_chain(context, src, steps=(("LOD", 0.35, 60.0), ("SLOD1", 0.1, 200.0))):
    from .props import new_guid

    made = []
    if src.loco.lod_distance <= 0.0:
        src.loco.lod_distance = 25.0
    for level, ratio, dist in steps:
        if any(c.loco.lod_parent == src and c.loco.lod_level == level for c in context.scene.objects):
            continue
        dup = src.copy()
        dup.data = src.data.copy()
        for k in ("loco_arch", "loco_sig", "loco_src_dir", "loco_collider_mode", "loco_lod_sigs"):
            if k in dup.data:
                del dup.data[k]
        dup.name = f"{src.name}_{level}"
        (src.users_collection[0] if src.users_collection else context.scene.collection).objects.link(dup)
        dup.loco.guid = new_guid()
        dup.loco.role = "INSTANCE"
        dup.loco.lod_level = level
        dup.loco.lod_parent = src
        dup.loco.lod_distance = dist
        dup.parent = src
        dup.matrix_parent_inverse = src.matrix_world.inverted()
        mod = dup.modifiers.new(name="LocoLODDecimate", type="DECIMATE")
        mod.ratio = ratio
        dup.hide_set(True)
        made.append(dup)
    # The HD record no longer describes the chain: export it again.
    for k in ("loco_arch", "loco_sig"):
        if k in src.data:
            del src.data[k]
    return made


# ---------------------------------------------------------------- engine jobs (bake)

class _Job:
    def __init__(self):
        self.proc = None
        self.name = ""
        self.lines = []
        self.started = 0.0
        self.code = None

    def running(self):
        return self.proc is not None and self.proc.poll() is None


JOB = _Job()


def _pump(proc):
    for line in proc.stdout:
        line = line.rstrip()
        if line.startswith("##"):
            JOB.lines.append(line)
            JOB.lines = JOB.lines[-12:]
    JOB.code = proc.wait()


def run_engine_job(name, exe, run_dir, env_extra):
    if JOB.running():
        return False, f"{JOB.name} is still running"
    env = os.environ.copy()
    env.update(env_extra)
    JOB.name, JOB.lines, JOB.code, JOB.started = name, [], None, time.time()
    JOB.proc = subprocess.Popen([str(exe)], cwd=str(run_dir), env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    threading.Thread(target=_pump, args=(JOB.proc,), daemon=True).start()
    return True, f"{name} started"


class LOCO_OT_bake_light(bpy.types.Operator):
    bl_idname = "loco.bake_light"
    bl_label = "Bake Light"
    bl_description = "Export the map and bake its light in loco_lab (window on the chosen monitor, closes itself); the game starts from the bake afterwards"

    @safe_execute
    def execute(self, context):
        sp = context.scene.loco
        exe = Path(bpy.path.abspath(sp.game_exe))
        if not exe.is_file():
            self.report({"ERROR"}, f"loco_lab.exe not found at {exe}")
            return {"CANCELLED"}
        res = exporter.export_scene(context.scene, sp.export_dir)
        run_dir = exe.parent.parent / "run"
        env = {
            "LOCO_SCENE": str(Path(res["scene_file"]).resolve()),
            "LOCO_BAKE_QUALITY": sp.bake_quality.lower(),
            "LOCO_BAKE_CACHE": "0",
            "LOCO_QUIT_AT": "0.5",
            "LOCO_UI": "0",
            "LOCO_DEV_SERVER": "0",
            "LOCO_MONITOR": str(max(1, sp.play_monitor)),
        }
        ok, msg = run_engine_job(f"light bake ({sp.bake_quality.lower()})", exe, run_dir if run_dir.is_dir() else exe.parent, env)
        self.report({"INFO"} if ok else {"WARNING"}, msg)
        return {"FINISHED"}


class LOCO_OT_pull_nav(bpy.types.Operator):
    bl_idname = "loco.pull_nav"
    bl_label = "Show Navmesh & Cover"
    bl_description = "Ask the running game to build the walkable grid and cover points of this map and draw them"

    @safe_execute
    def execute(self, context):
        if not LINK.online:
            self.report({"WARNING"}, "Start the game first (Ctrl+P) or connect to it")
            return {"CANCELLED"}
        _, data = LINK.request_now("GET", f"/debug/nav?cell={context.scene.loco.nav_cell:.2f}", timeout=30.0)
        overlay.NAV["cells"] = [tuple(c) for c in data.get("cells", [])]
        overlay.NAV["cover"] = data.get("cover", [])
        overlay.NAV["cell"] = float(data.get("cell", 0.5))
        context.scene.loco.show_nav = True
        overlay.mark_dirty()
        self.report({"INFO"}, f"{len(overlay.NAV['cells'])} walkable cells, {len(overlay.NAV['cover'])} cover points ({data.get('ms', 0):.0f} ms in the game)")
        return {"FINISHED"}


class LOCO_OT_open_test_level(bpy.types.Operator):
    bl_idname = "loco.open_test_level"
    bl_label = "Open Test Level"
    bl_description = "Open the test level's .blend (or import its scene.json when there is no .blend)"

    @safe_execute
    def execute(self, context):
        from . import assets_browser, importer

        root = assets_browser.find_project_root(context.scene)
        blend = root / "assets" / "maps" / "test_level" / "test_level.blend"
        if blend.is_file():
            bpy.ops.wm.open_mainfile(filepath=str(blend))
            return {"FINISHED"}
        sj = root / "assets" / "maps" / "test_level" / "scene.json"
        if not sj.is_file():
            self.report({"ERROR"}, f"no test level at {sj.parent}")
            return {"CANCELLED"}
        importer.import_scene_json_to_blender(context.scene, str(sj), clear_scene=True)
        from . import editor_layout

        editor_layout.open_after_import(context)
        return {"FINISHED"}


# ---------------------------------------------------------------- panels

def _panel(cls_name, label, order, closed=True):
    def deco(fn):
        attrs = {
            "bl_label": label,
            "bl_idname": cls_name,
            "bl_space_type": "VIEW_3D",
            "bl_region_type": "UI",
            "bl_category": "LocoLab",
            "bl_order": order,
            "draw": fn,
        }
        if closed:
            attrs["bl_options"] = {"DEFAULT_CLOSED"}
        return type(cls_name, (bpy.types.Panel,), attrs)

    return deco


@_panel("LOCO_PT_place", "Place & Paint", 2, closed=False)
def LOCO_PT_place(self, context):
    sp = context.scene.loco
    layout = self.layout
    it = sp.asset_index
    name = context.scene.loco_assets[it].label if 0 <= it < len(context.scene.loco_assets) else "(pick an asset above)"
    layout.label(text=f"Asset: {name}", icon="OUTLINER_OB_GROUP_INSTANCE")
    row = layout.row()
    row.scale_y = 1.3
    row.operator("loco.place_mode", icon="BRUSH_DATA")
    col = layout.column(align=True)
    col.prop(sp, "place_grid")
    row = col.row(align=True)
    row.prop(sp, "place_random_yaw", toggle=True)
    row.prop(sp, "place_align_normal", toggle=True)
    col.prop(sp, "place_random_scale", slider=True)
    col = layout.column(align=True)
    col.label(text="Paint (drag):")
    row = col.row(align=True)
    row.prop(sp, "paint_spacing")
    row.prop(sp, "paint_radius")
    col.prop(sp, "paint_count")
    row = layout.row(align=True)
    row.operator("loco.drop_to_ground", icon="TRIA_DOWN_BAR")
    row.operator("loco.randomize", icon="FILE_REFRESH")


@_panel("LOCO_PT_layers", "Layers", 5)
def LOCO_PT_layers(self, context):
    layout = self.layout
    col = layout.column(align=True)
    for label, roles, icon in ROLE_GROUPS:
        objs = objects_in_group(context.scene, roles)
        if not objs:
            continue
        shown = sum(1 for o in objs if not o.hide_get())
        row = col.row(align=True)
        op = row.operator("loco.layer_visibility", text="", icon="HIDE_OFF" if shown else "HIDE_ON", emboss=False)
        op.group = label
        row.label(text=f"{label}  {shown}/{len(objs)}", icon=icon)
        op = row.operator("loco.layer_select", text="", icon="RESTRICT_SELECT_OFF")
        op.group = label


@_panel("LOCO_PT_view", "Debug View", 6)
def LOCO_PT_view(self, context):
    sp = context.scene.loco
    layout = self.layout
    col = layout.column(align=True)
    col.prop(sp, "show_collision")
    col.prop(sp, "show_volumes")
    col.prop(sp, "show_lights")
    col.prop(sp, "show_spawns")
    row = col.row(align=True)
    row.prop(sp, "show_nav")
    row.operator("loco.pull_nav", text="", icon="FILE_REFRESH")
    layout.prop(sp, "nav_cell")
    row = layout.row(align=True)
    op = row.operator("loco.viewport_detail", text="Light Viewport", icon="SHADING_BBOX")
    op.mode = "LIGHT"
    op = row.operator("loco.viewport_detail", text="Full", icon="SHADING_TEXTURE")
    op.mode = "FULL"


@_panel("LOCO_PT_engine", "Engine Tools", 7)
def LOCO_PT_engine(self, context):
    sp = context.scene.loco
    layout = self.layout
    box = layout.box()
    box.label(text="Light", icon="LIGHT_SUN")
    row = box.row(align=True)
    row.prop(sp, "bake_quality", text="")
    row.operator("loco.bake_light", icon="RENDER_STILL")
    if JOB.name:
        state = "running" if JOB.running() else ("done" if JOB.code == 0 else f"ended with {JOB.code}")
        box.label(text=f"{JOB.name}: {state} ({time.time() - JOB.started:.0f} s)")
        for ln in JOB.lines[-4:]:
            box.label(text=ln[:70])
    box = layout.box()
    box.label(text="LOD", icon="MOD_DECIM")
    box.operator("loco.auto_lod")
    box = layout.box()
    box.label(text="Police navmesh & cover", icon="MOD_LATTICE")
    box.operator("loco.pull_nav")
    box = layout.box()
    box.label(text="Maps", icon="FILE_BLEND")
    box.operator("loco.open_test_level", icon="FILE_FOLDER")
    box.operator("loco.reload_addon", icon="FILE_REFRESH")


@_panel("LOCO_PT_keys", "Shortcuts", 8)
def LOCO_PT_keys(self, context):
    layout = self.layout
    on = keymap.unity_keys_enabled()
    layout.operator("loco.toggle_unity_keys", text="Unity Shortcuts: ON" if on else "Unity Shortcuts: OFF", icon="CHECKBOX_HLT" if on else "CHECKBOX_DEHLT", depress=on)
    col = layout.column(align=True)
    for ln in keymap.__doc__.strip().splitlines()[2:9]:
        col.label(text=ln.strip())


CLASSES = (
    LOCO_OT_layer_visibility,
    LOCO_OT_layer_select,
    LOCO_OT_viewport_detail,
    LOCO_OT_auto_lod,
    LOCO_OT_bake_light,
    LOCO_OT_pull_nav,
    LOCO_OT_open_test_level,
    LOCO_PT_place,
    LOCO_PT_layers,
    LOCO_PT_view,
    LOCO_PT_engine,
    LOCO_PT_keys,
)


def _redraw_timer():
    if JOB.running() or (JOB.name and JOB.code is not None and time.time() - JOB.started < 600):
        for w in bpy.context.window_manager.windows:
            for a in w.screen.areas:
                if a.type == "VIEW_3D":
                    a.tag_redraw()
    return 1.0


def register():
    for c in CLASSES:
        bpy.utils.register_class(c)
    if not bpy.app.background and not bpy.app.timers.is_registered(_redraw_timer):
        bpy.app.timers.register(_redraw_timer, first_interval=1.0, persistent=True)


def unregister():
    if bpy.app.timers.is_registered(_redraw_timer):
        bpy.app.timers.unregister(_redraw_timer)
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)

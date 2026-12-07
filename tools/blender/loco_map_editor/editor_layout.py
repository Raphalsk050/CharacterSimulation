"""The LocoLab workspace: Blender laid out as the game's editor.

  Hierarchy (Outliner) | Scene (3D view, Play in its header)     | Inspector (Properties)
  Project (Asset Browser on "LocoLab Assets")  | Console (Info)  |

The workspace comes from layout.blend next to this file (made once by layout_template_steps()
from Blender's own Layout); ensure_workspace() appends it when the file has none and sets its
editors up. In the LocoLab workspace the Properties editor shows the game's panels only
(inspector.py): Blender's own object and scene panels are hidden there and nowhere else.
"""

from pathlib import Path

import bpy

from . import asset_library, keymap, play
from .util import guarded, problem, safe_execute

WS_NAME = "LocoLab"
TEMPLATE = Path(__file__).resolve().parent / "layout.blend"


def _prefs():
    try:
        return bpy.context.preferences.addons[__package__].preferences
    except Exception:
        return None


def in_locolab(context) -> bool:
    ws = getattr(context, "workspace", None)
    return ws is not None and ws.name.startswith(WS_NAME)


# ---------------------------------------------------------------- building the template

def _areas(screen, kind):
    return [a for a in screen.areas if a.type == kind]


def _op_in(context, win, area, op, **kw):
    region = next(r for r in area.regions if r.type == "WINDOW")
    with context.temp_override(window=win, screen=win.screen, area=area, region=region):
        op(**kw)


def layout_template_steps(context, win, out: Path = TEMPLATE):
    """From Blender's factory Layout in `win`: makes the LocoLab workspace and writes it to out.

    A generator: area sizes change only when the event loop runs, so the caller resumes it from
    a timer after each step (run_steps). Needs a window (not -b). Duplicate Layout, close the
    outliner (the properties take the whole right side) and the timeline, then cut the 3D view
    into hierarchy | scene over project | console.
    """
    with context.temp_override(window=win, screen=win.screen):
        bpy.ops.workspace.duplicate()
    yield
    ws = win.workspace
    ws.name = WS_NAME
    for a in _areas(win.screen, "OUTLINER"):
        _op_in(context, win, a, bpy.ops.screen.area_close)
    yield
    for a in _areas(win.screen, "DOPESHEET_EDITOR") + _areas(win.screen, "TIMELINE"):
        _op_in(context, win, a, bpy.ops.screen.area_close)
    yield
    view = max(_areas(win.screen, "VIEW_3D"), key=lambda a: a.width * a.height)
    _op_in(context, win, view, bpy.ops.screen.area_split, direction="HORIZONTAL", factor=0.28)
    yield
    views = _areas(win.screen, "VIEW_3D")
    bottom = min(views, key=lambda a: a.y)
    _op_in(context, win, bottom, bpy.ops.screen.area_split, direction="VERTICAL", factor=0.78)
    yield
    views = _areas(win.screen, "VIEW_3D")
    top = max(views, key=lambda a: a.y)
    _op_in(context, win, top, bpy.ops.screen.area_split, direction="VERTICAL", factor=0.18)
    yield
    views = _areas(win.screen, "VIEW_3D")
    top_y = max(a.y for a in views)
    tops = sorted([a for a in views if a.y == top_y], key=lambda a: a.x)
    bottoms = sorted([a for a in views if a.y != top_y], key=lambda a: a.x)
    tops[0].type = "OUTLINER"
    bottoms[0].type = "FILE_BROWSER"
    bottoms[0].ui_type = "ASSETS"
    bottoms[-1].type = "INFO"
    yield
    configure_screen(win.screen)
    bpy.data.libraries.write(str(out), {ws}, fake_user=True, compress=True)
    print(f"## loco_map_editor: layout template {[(a.type, a.x, a.y, a.width, a.height) for a in win.screen.areas]}", flush=True)


def run_steps(gen, interval=0.2, done=None):
    """Drives a step generator from a timer; calls done() at the end."""

    def step():
        try:
            next(gen)
            return interval
        except StopIteration:
            if done is not None:
                done()
            return None
        except Exception as exc:
            problem(f"editor layout step failed: {exc}")
            return None

    bpy.app.timers.register(step, first_interval=interval)


# ---------------------------------------------------------------- setting the editors up

def _toggle_sidebar(screen, area):
    """Flips the 3D view's sidebar. Setting show_region_ui outside a window context crashes Blender."""
    win = next((w for w in bpy.context.window_manager.windows if w.screen == screen), None)
    if win is None:
        return
    with bpy.context.temp_override(window=win, screen=screen, area=area):
        bpy.ops.wm.context_toggle(data_path="space_data.show_region_ui")


def configure_screen(screen):
    for area in screen.areas:
        space = area.spaces.active
        if area.type == "OUTLINER":
            space.display_mode = "VIEW_LAYER"
            for attr, val in (("show_restrict_column_select", True), ("show_restrict_column_viewport", False),
                              ("show_restrict_column_render", False),
                              ("use_filter_object_content", False), ("use_filter_children", True),
                              ("use_sort_alphabetical", False)):
                if hasattr(space, attr):
                    setattr(space, attr, val)
        elif area.type == "PROPERTIES":
            try:
                space.context = "OBJECT"
            except Exception:
                pass
        elif area.type == "VIEW_3D":
            if space.show_region_ui:
                _toggle_sidebar(screen, area)
            space.show_region_toolbar = True
            space.overlay.show_floor = True
        elif area.type == "FILE_BROWSER" and area.ui_type == "ASSETS":
            params = space.params
            if params is None:
                continue
            try:
                params.asset_library_reference = asset_library.LIB_NAME
            except Exception:
                pass
            for attr, val in (("display_type", "THUMBNAIL"), ("display_size", 96)):
                try:
                    setattr(params, attr, val)
                except Exception:
                    pass


@guarded
def ensure_workspace(context, activate=True):
    """The LocoLab workspace in this file (appended from the template when missing), set up."""
    ws = bpy.data.workspaces.get(WS_NAME)
    win = context.window or (context.window_manager.windows[0] if context.window_manager.windows else None)
    if ws is None:
        if not TEMPLATE.is_file():
            problem(f"editor layout template missing: {TEMPLATE}")
            return None
        if win is None:
            return None
        with context.temp_override(window=win):
            bpy.ops.workspace.append_activate(idname=WS_NAME, filepath=str(TEMPLATE))
        ws = bpy.data.workspaces.get(WS_NAME)
    if ws is None:
        return None
    if activate and win is not None and win.workspace != ws:
        win.workspace = ws
    for screen in ws.screens:
        configure_screen(screen)
    return ws


def prepare_library(scene):
    """Builds (when stale) and registers the asset library the Project area shows."""
    res = asset_library.build_library(scene)
    asset_library.register_library()
    return res


class LOCO_OT_editor_layout(bpy.types.Operator):
    bl_idname = "loco.editor_layout"
    bl_label = "Editor Layout"
    bl_description = "Switch to the LocoLab workspace: Hierarchy, Scene, Inspector, Project (game assets) and Console"

    @safe_execute
    def execute(self, context):
        prepare_library(context.scene)
        ws = ensure_workspace(context)
        if ws is None:
            self.report({"WARNING"}, "LocoLab layout not available (see Problems)")
            return {"CANCELLED"}
        return {"FINISHED"}


# ---------------------------------------------------------------- header, menus, popovers

def draw_play_header(self, context):
    layout = self.layout
    sp = getattr(context.scene, "loco", None)
    if sp is None:
        return
    running = play.running()
    row = layout.row(align=True)
    row.separator_spacer()
    row.operator("loco.launch_game", text="Stop" if running else "Play", icon="SNAP_FACE" if running else "PLAY")
    sub = row.row(align=True)
    sub.enabled = running
    sub.operator("loco.pause_game", text="", icon="PAUSE")
    live = sp.live_enabled
    row.label(text=("Live: " + ("on" if "Connected" in sp.live_status or "connected" in sp.live_status else "connecting")) if live else "Live: off",
              icon="LINKED" if live else "UNLINKED")
    layout.popover("LOCO_PT_layers_popover", text="Layers")


class LOCO_PT_layers_popover(bpy.types.Panel):
    bl_label = "Layers"
    bl_idname = "LOCO_PT_layers_popover"
    bl_space_type = "VIEW_3D"
    bl_region_type = "HEADER"
    bl_ui_units_x = 14

    def draw(self, context):
        from .tools_panel import ROLE_GROUPS, objects_in_group

        layout = self.layout
        col = layout.column(align=True)
        any_rows = False
        for label, roles, icon in ROLE_GROUPS:
            objs = objects_in_group(context.scene, roles)
            if not objs:
                continue
            any_rows = True
            shown = sum(1 for o in objs if not o.hide_get())
            locked = all(o.hide_select for o in objs)
            row = col.row(align=True)
            op = row.operator("loco.layer_visibility", text="", icon="HIDE_OFF" if shown else "HIDE_ON", emboss=False)
            op.group = label
            op = row.operator("loco.layer_lock", text="", icon="LOCKED" if locked else "UNLOCKED", emboss=False)
            op.group = label
            row.label(text=f"{label}  {shown}/{len(objs)}", icon=icon)
            op = row.operator("loco.layer_select", text="", icon="RESTRICT_SELECT_OFF")
            op.group = label
        if not any_rows:
            col.label(text="No game objects in this scene")
        row = layout.row(align=True)
        row.label(text="Viewport:")
        op = row.operator("loco.viewport_detail", text="Light", icon="SHADING_BBOX")
        op.mode = "LIGHT"
        op = row.operator("loco.viewport_detail", text="Full", icon="SHADING_TEXTURE")
        op.mode = "FULL"


class LOCO_OT_layer_lock(bpy.types.Operator):
    bl_idname = "loco.layer_lock"
    bl_label = "Lock Layer"
    bl_description = "Lock or unlock this kind of object against clicks in the viewport (the floor, for example)"

    group: bpy.props.StringProperty()

    @safe_execute
    def execute(self, context):
        from .tools_panel import ROLE_GROUPS, objects_in_group

        roles = next(g[1] for g in ROLE_GROUPS if g[0] == self.group)
        objs = objects_in_group(context.scene, roles)
        lock = not all(o.hide_select for o in objs)
        for o in objs:
            o.hide_select = lock
            if lock:
                o.select_set(False)
        return {"FINISHED"}


class LOCO_PT_overlay_debug(bpy.types.Panel):
    bl_label = "LocoLab"
    bl_idname = "LOCO_PT_overlay_debug"
    bl_space_type = "VIEW_3D"
    bl_region_type = "HEADER"
    bl_parent_id = "VIEW3D_PT_overlay"

    def draw(self, context):
        sp = context.scene.loco
        col = self.layout.column(align=True)
        row = col.row(align=True)
        row.prop(sp, "show_volumes")
        row.prop(sp, "show_spawns")
        row = col.row(align=True)
        row.prop(sp, "show_collision")
        row.prop(sp, "show_lights")
        row = col.row(align=True)
        row.prop(sp, "show_nav")
        row.operator("loco.pull_nav", text="", icon="FILE_REFRESH")
        row.prop(sp, "nav_cell", text="Cell")


class LOCO_MT_main(bpy.types.Menu):
    bl_label = "LocoLab"
    bl_idname = "LOCO_MT_main"

    def draw(self, context):
        layout = self.layout
        running = play.running()
        layout.operator("loco.launch_game", text="Stop" if running else "Play", icon="PLAY").spawn = ""
        layout.operator("loco.pause_game", text="Pause / Resume", icon="PAUSE")
        layout.separator()
        layout.operator("loco.export_scene", text="Export Scene", icon="EXPORT")
        layout.operator("loco.live_reload", text="Export & Reload Game", icon="FILE_REFRESH")
        layout.operator("loco.import_scene", text="Import scene.json...", icon="IMPORT")
        layout.operator("loco.open_test_level", icon="FILE_FOLDER")
        layout.separator()
        layout.operator("loco.bake_light", icon="LIGHT_SUN")
        layout.operator("loco.pull_nav", icon="MOD_LATTICE")
        layout.separator()
        layout.operator("loco.editor_layout", icon="WORKSPACE")
        on = keymap.unity_keys_enabled()
        layout.operator("loco.toggle_unity_keys", text="Unity Shortcuts", icon="CHECKBOX_HLT" if on else "CHECKBOX_DEHLT")
        layout.operator("loco.reload_addon", icon="FILE_REFRESH")


def draw_topbar_menu(self, context):
    self.layout.menu("LOCO_MT_main")


ADD_ITEMS = (
    ("player_spawn", "Player Spawn", "ARMATURE_DATA"),
    ("npc_idle", "NPC Spawn", "OUTLINER_OB_ARMATURE"),
    ("npc_police", "Police Officer", "OUTLINER_OB_ARMATURE"),
    ("hatchback", "Car Spawn", "AUTO"),
    ("crate", "Physics Prop", "PACKAGE"),
    ("prim_floor", "Primitive Box (floor)", "MESH_CUBE"),
    ("prim_wall", "Primitive Box (wall)", "MESH_CUBE"),
    ("light_point", "Point Light", "LIGHT_POINT"),
    ("light_spot", "Spot Light", "LIGHT_SPOT"),
    ("zone", "Lighting / Fog Zone", "LIGHTPROBE_VOLUME"),
    ("vfx_water", "Water Volume", "MATFLUID"),
    ("vfx_cloud", "Volumetric Cloud Bank", "OUTLINER_OB_VOLUME"),
    ("milo_room", "MILO Room", "HOME"),
    ("milo_portal", "MILO Portal", "MESH_PLANE"),
    ("occluder", "Occluder", "MOD_MASK"),
    ("panel_glass", "Breakable Panel", "MOD_EXPLODE"),
    ("teleport_pad", "Teleport Pad", "CON_LOCLIKE"),
    ("marker", "Teleport Marker", "EMPTY_AXIS"),
    ("label", "3D Label", "FONT_DATA"),
)


class LOCO_OT_add_asset(bpy.types.Operator):
    bl_idname = "loco.add_asset"
    bl_label = "Add Game Object"
    bl_description = "Add this game object at the 3D cursor"
    bl_options = {"REGISTER", "UNDO"}

    asset_id: bpy.props.StringProperty()

    @safe_execute
    def execute(self, context):
        from . import assets_browser

        scene = context.scene
        if len(scene.loco_assets) == 0:
            assets_browser.scan_project_assets(scene, build_thumbs=False)
        item = next((it for it in scene.loco_assets if it.asset_id == self.asset_id), None)
        if item is None:
            self.report({"WARNING"}, f"'{self.asset_id}' is not in the asset catalog")
            return {"CANCELLED"}
        obj = assets_browser.place_asset(context, item)
        if obj is None:
            return {"CANCELLED"}
        for o in context.selected_objects:
            o.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
        return {"FINISHED"}


class LOCO_MT_add(bpy.types.Menu):
    bl_label = "LocoLab"
    bl_idname = "LOCO_MT_add"

    def draw(self, context):
        self.layout.operator("loco.terrain_add", text="Terrain (Landscape)", icon="MESH_GRID")
        for aid, label, icon in ADD_ITEMS:
            self.layout.operator("loco.add_asset", text=label, icon=icon).asset_id = aid


def draw_add_menu(self, context):
    self.layout.separator()
    self.layout.menu("LOCO_MT_add", icon="WORLD")


def draw_context_menu(self, context):
    layout = self.layout
    layout.separator()
    layout.label(text="LocoLab")
    layout.operator("loco.drop_to_ground")
    layout.operator("loco.randomize")
    layout.operator("loco.auto_lod")
    layout.operator("loco.new_guid")


# ---------------------------------------------------------------- Blender's panels in the inspector

HIDE_CONTEXTS = ("object", "scene")
KEEP = {"OBJECT_PT_context_object"}  # the name field at the top
_patched = {}  # class -> original poll (or None)


def _hide_wrapper(orig):
    def poll(cls, context):
        p = _prefs()
        if in_locolab(context) and (p is None or p.hide_blender_panels):
            return False
        return orig.__func__(cls, context) if orig is not None else True

    return classmethod(poll)


def _all_panels():
    seen, todo = [], list(bpy.types.Panel.__subclasses__())
    while todo:
        cls = todo.pop()
        if cls in seen:
            continue
        seen.append(cls)
        todo.extend(cls.__subclasses__())
    return seen


def _blender_panels():
    """Blender's registered object/scene panels, children included, parents before children."""
    panels = [c for c in _all_panels() if getattr(c, "is_registered", False) and getattr(c, "bl_space_type", "") == "PROPERTIES"]
    by_id = {getattr(c, "bl_idname", c.__name__): c for c in panels}

    def top(cls):
        seen = set()
        while getattr(cls, "bl_parent_id", "") and cls not in seen:
            seen.add(cls)
            parent = by_id.get(cls.bl_parent_id)
            if parent is None:
                break
            cls = parent
        return cls

    def depth(cls):
        d, seen = 0, set()
        while getattr(cls, "bl_parent_id", "") and cls not in seen and cls.bl_parent_id in by_id:
            seen.add(cls)
            cls = by_id[cls.bl_parent_id]
            d += 1
        return d

    out = []
    for cls in panels:
        root = top(cls)
        idname = getattr(root, "bl_idname", root.__name__)
        if getattr(root, "bl_context", "") not in HIDE_CONTEXTS or idname.startswith("LOCO_") or idname in KEEP:
            continue
        out.append(cls)
    return sorted(out, key=depth)


def hide_blender_panels():
    """Re-registers Blender's object/scene panels with a poll that hides them in LocoLab.

    A child panel follows its parent's unregister, so the whole family goes out (children first)
    and comes back (parents first); only the top panels get the wrapped poll.
    """
    family = [c for c in _blender_panels() if c not in _patched]
    if not family:
        return
    for cls in reversed(family):
        try:
            bpy.utils.unregister_class(cls)
        except Exception as exc:
            print(f"## loco_map_editor: cannot take out {cls.__name__}: {exc}")
    for cls in family:
        orig = cls.__dict__.get("poll")
        if not getattr(cls, "bl_parent_id", ""):
            cls.poll = _hide_wrapper(orig if orig is not None else getattr(cls, "poll", None))
        _patched[cls] = orig
        try:
            bpy.utils.register_class(cls)
        except Exception as exc:
            print(f"## loco_map_editor: cannot wrap {cls.__name__}: {exc}")


def restore_blender_panels():
    family = [(c, o) for c, o in _patched.items() if getattr(c, "is_registered", False)]
    for cls, _orig in reversed(family):
        try:
            bpy.utils.unregister_class(cls)
        except Exception as exc:
            print(f"## loco_map_editor: cannot take out {cls.__name__}: {exc}")
    for cls, orig in family:
        if not getattr(cls, "bl_parent_id", ""):
            if orig is None:
                if "poll" in cls.__dict__:
                    del cls.poll
            else:
                cls.poll = orig
        try:
            bpy.utils.register_class(cls)
        except Exception as exc:
            print(f"## loco_map_editor: cannot restore {cls.__name__}: {exc}")
    _patched.clear()


# ---------------------------------------------------------------- opening maps in the layout

def _auto_layout() -> bool:
    p = _prefs()
    return not bpy.app.background and (p is None or p.auto_layout)


def is_map(scene) -> bool:
    return scene is not None and any(o.loco.role != "INSTANCE" or o.loco.guid for o in list(scene.objects)[:200])


@guarded
def open_after_import(context):
    """After a map import: the asset library and, when the setting is on, the LocoLab workspace."""
    if not _auto_layout():
        return None
    prepare_library(context.scene)
    return ensure_workspace(context)


@bpy.app.handlers.persistent
def _on_load_post(_dummy):
    hide_blender_panels()  # panels of add-ons that came up after this one
    if _auto_layout() and is_map(bpy.context.scene):
        bpy.app.timers.register(lambda: (ensure_workspace(bpy.context), None)[1], first_interval=0.3)


def _late_hide():
    hide_blender_panels()
    return None


CLASSES = (
    LOCO_OT_editor_layout,
    LOCO_PT_layers_popover,
    LOCO_OT_layer_lock,
    LOCO_PT_overlay_debug,
    LOCO_MT_main,
    LOCO_OT_add_asset,
    LOCO_MT_add,
)


def register():
    for c in CLASSES:
        bpy.utils.register_class(c)
    bpy.types.VIEW3D_HT_header.append(draw_play_header)
    bpy.types.TOPBAR_MT_editor_menus.append(draw_topbar_menu)
    bpy.types.VIEW3D_MT_add.append(draw_add_menu)
    bpy.types.VIEW3D_MT_object_context_menu.append(draw_context_menu)
    hide_blender_panels()
    bpy.app.timers.register(_late_hide, first_interval=1.0)
    if _on_load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_post)


def unregister():
    if bpy.app.timers.is_registered(_late_hide):
        bpy.app.timers.unregister(_late_hide)
    if _on_load_post in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load_post)
    restore_blender_panels()
    bpy.types.VIEW3D_MT_object_context_menu.remove(draw_context_menu)
    bpy.types.VIEW3D_MT_add.remove(draw_add_menu)
    bpy.types.TOPBAR_MT_editor_menus.remove(draw_topbar_menu)
    bpy.types.VIEW3D_HT_header.remove(draw_play_header)
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)

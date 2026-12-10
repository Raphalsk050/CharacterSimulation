"""Inspector: the game's panels in the Properties editor.

Object tab: what the game reads from the selected object (role, GUID, transform, the role's
fields, collision, LOD). Scene tab: the map, play and live sync, and the engine's tools.
In the LocoLab workspace Blender's own object and scene panels are hidden (editor_layout.py).
"""

import time

import bpy

from . import play, tools_panel
from . import props as props_mod
from .props import ROLE_ITEMS
from .util import problem_lines, safe_execute

ROLE_LABEL = {r[0]: r[1] for r in ROLE_ITEMS}


def _obj_panel(idname, label, order, closed=False):
    def deco(fn):
        attrs = {
            "bl_label": label, "bl_idname": idname, "bl_space_type": "PROPERTIES", "bl_region_type": "WINDOW",
            "bl_context": "object", "bl_order": order, "draw": fn,
            "poll": classmethod(lambda cls, ctx: ctx.object is not None),
        }
        if closed:
            attrs["bl_options"] = {"DEFAULT_CLOSED"}
        return type(idname, (bpy.types.Panel,), attrs)

    return deco


def _scene_panel(idname, label, order, closed=False, poll=None):
    def deco(fn):
        attrs = {
            "bl_label": label, "bl_idname": idname, "bl_space_type": "PROPERTIES", "bl_region_type": "WINDOW",
            "bl_context": "scene", "bl_order": order, "draw": fn,
        }
        if poll is not None:
            attrs["poll"] = classmethod(poll)
        if closed:
            attrs["bl_options"] = {"DEFAULT_CLOSED"}
        return type(idname, (bpy.types.Panel,), attrs)

    return deco


# ---------------------------------------------------------------- Object tab

@_obj_panel("LOCO_PT_insp_entity", "Game Object", 0)
def LOCO_PT_insp_entity(self, context):
    obj = context.object
    layout = self.layout
    if obj.type == "LIGHT":
        layout.label(text="Light", icon="LIGHT")
    else:
        layout.prop(obj.loco, "role")
    row = layout.row(align=True)
    row.prop(obj.loco, "guid", text="GUID")
    row.operator("loco.new_guid", text="", icon="FILE_REFRESH")


@_obj_panel("LOCO_PT_insp_transform", "Transform", 1)
def LOCO_PT_insp_transform(self, context):
    obj = context.object
    col = self.layout.column()
    col.prop(obj, "location")
    if obj.rotation_mode == "QUATERNION":
        col.prop(obj, "rotation_quaternion", text="Rotation")
    else:
        col.prop(obj, "rotation_euler", text="Rotation")
    col.prop(obj, "scale")


def draw_role_fields(layout, obj):
    lp = obj.loco
    role = lp.role
    if obj.type == "LIGHT":
        layout.prop(lp, "light_range")
        layout.prop(lp, "light_haze")
        layout.prop(lp, "light_intensity_override")
        layout.label(text="Colour, power and cone: the light's own panel (Data tab)")
        return
    if role == "INSTANCE":
        layout.prop(lp, "archetype_id")
        layout.prop(lp, "room_name")
    elif role == "BOX":
        layout.prop(obj, "color", text="Colour")
        layout.prop(lp, "box_shape")
        row = layout.row(align=True)
        row.prop(lp, "box_walkway")
        row.prop(lp, "box_glass")
        row.prop(lp, "box_shade")
        layout.prop(lp, "box_friction")
        layout.prop(lp, "box_bevel")
        layout.prop(lp, "box_glow")
        row = layout.row(align=True)
        row.prop(lp, "box_metallic")
        row.prop(lp, "box_roughness")
    elif role == "ROOM":
        layout.prop(lp, "interior_name")
        layout.prop(lp, "room_name")
        layout.prop(lp, "timecycle")
    elif role == "PORTAL":
        layout.prop(lp, "interior_name")
        layout.prop(lp, "portal_room_a")
        layout.prop(lp, "portal_room_b")
        layout.prop(lp, "portal_fade")
        row = layout.row(align=True)
        row.prop(lp, "portal_enabled")
        row.prop(lp, "portal_one_way")
    elif role == "PANEL":
        layout.prop(lp, "panel_kind")
        layout.prop(lp, "panel_held")
        layout.prop(lp, "panel_color")
        layout.prop(lp, "panel_strength")
    elif role == "CAR_SPAWN":
        layout.prop(lp, "car_model")
        layout.prop(lp, "car_driver")
        row = layout.row(align=True)
        row.prop(lp, "car_use_paint")
        sub = row.row()
        sub.enabled = lp.car_use_paint
        sub.prop(lp, "car_paint", text="")
    elif role == "NPC_SPAWN":
        layout.prop(lp, "npc_behaviour")
        layout.prop(lp, "npc_weapon")
        layout.prop(lp, "npc_tint")
        layout.prop(lp, "npc_immortal")
        layout.prop(lp, "npc_waypoints_json")
    elif role == "PROP_SPAWN":
        layout.prop(lp, "prop_preset")
    elif role == "PLANT":
        layout.prop(lp, "plant_role")
        layout.prop(lp, "plant_variant")
    elif role == "TERRAIN":
        from . import terrain
        g = terrain.grid_of(obj) if obj.type == "MESH" else None
        if g:
            layout.label(text=f"{g[0]} x {g[1]} vertices, one every {g[2]:g} m ({(g[0] - 1) * g[2]:g} x {(g[1] - 1) * g[2]:g} m)")
        for p in (terrain.check(obj) if obj.type == "MESH" else ["not a mesh"]):
            layout.label(text=p, icon="ERROR")
        row = layout.row(align=True)
        row.operator("wm.tool_set_by_id", text="Sculpt", icon="SCULPTMODE_HLT").name = "loco.terrain_sculpt"
        row.operator("wm.tool_set_by_id", text="Paint", icon="BRUSH_DATA").name = "loco.terrain_paint"
        terrain.draw_layers(layout, obj)
        row = layout.row(align=True)
        row.operator("wm.tool_set_by_id", text="Foliage Paint", icon="OUTLINER_OB_POINTCLOUD").name = "loco.terrain_foliage"
        from . import foliage
        foliage.draw_kinds(layout, obj)
    elif role == "FOLIAGE":
        from . import foliage
        layout.operator("wm.tool_set_by_id", text="Foliage Paint", icon="OUTLINER_OB_POINTCLOUD").name = "loco.terrain_foliage"
        foliage.draw_kinds(layout, obj)
    elif role == "TELEPORT_PAD":
        layout.prop(lp, "marker_name")
        layout.prop(lp, "portal_target")
        layout.prop(lp, "portal_radius")
    elif role == "ZONE":
        layout.prop(lp, "zone_name")
        row = layout.row(align=True)
        row.prop(lp, "zone_night")
        row.prop(lp, "zone_bands")
        row.prop(lp, "zone_open_sky")
        layout.prop(lp, "zone_ambient")
        col = layout.column(align=True)
        for p in ("zone_sky_light", "zone_sun", "zone_exposure"):
            col.prop(lp, p)
        row = layout.row(align=True)
        row.prop(lp, "zone_sky_physical")
        col = layout.column(align=True)
        col.label(text="Fog")
        for p, t in (("zone_fog_density", "Density"), ("zone_fog_falloff", "Falloff"), ("zone_fog_base", "Base (m)"), ("zone_fog_far", "Far (m)"), ("zone_haze", "Haze"), ("zone_dust", "Dust")):
            col.prop(lp, p, text=t)
        col = layout.column(align=True)
        col.label(text="Baked Light")
        col.prop(lp, "zone_probe_spacing", text="")
        col.prop(lp, "zone_light_texel")
    elif role == "WATER":
        layout.prop(lp, "water_tint")
        col = layout.column(align=True)
        for p in ("water_clarity", "water_chop", "water_density"):
            col.prop(lp, p)
        layout.prop(lp, "water_current")
        layout.prop(lp, "water_drawn")
    elif role == "CLOUD":
        for p in ("cloud_bank", "cloud_coverage", "cloud_density", "cloud_billow", "cloud_wind", "cloud_seed"):
            layout.prop(lp, p)
    elif role in ("MARKER", "PLAYER_SPAWN"):
        layout.prop(lp, "marker_name")
    elif role == "LABEL":
        layout.prop(lp, "label_text")
    else:
        layout.label(text="No fields for this role")


class LOCO_PT_insp_role(bpy.types.Panel):
    bl_label = "Role"
    bl_idname = "LOCO_PT_insp_role"
    bl_space_type = "PROPERTIES"
    bl_region_type = "WINDOW"
    bl_context = "object"
    bl_order = 2

    @classmethod
    def poll(cls, context):
        return context.object is not None

    def draw_header(self, context):
        obj = context.object
        self.layout.label(text="Light" if obj.type == "LIGHT" else ROLE_LABEL.get(obj.loco.role, obj.loco.role))

    def draw(self, context):
        draw_role_fields(self.layout, context.object)


class LOCO_PT_insp_collision(bpy.types.Panel):
    bl_label = "Collision & Surface"
    bl_idname = "LOCO_PT_insp_collision"
    bl_space_type = "PROPERTIES"
    bl_region_type = "WINDOW"
    bl_context = "object"
    bl_order = 3

    @classmethod
    def poll(cls, context):
        o = context.object
        return o is not None and o.type != "LIGHT" and o.loco.role in ("INSTANCE", "BOX", "PLANT")

    def draw(self, context):
        lp = context.object.loco
        layout = self.layout
        if lp.role == "INSTANCE":
            layout.prop(lp, "collider")
        if lp.role != "PLANT":
            layout.prop(lp, "surface")
        row = layout.row(align=True)
        if lp.role != "PLANT":
            row.prop(lp, "collide")
            row.prop(lp, "climbable")
        row.prop(lp, "cast_shadows")


class LOCO_PT_insp_lod(bpy.types.Panel):
    bl_label = "LOD"
    bl_idname = "LOCO_PT_insp_lod"
    bl_space_type = "PROPERTIES"
    bl_region_type = "WINDOW"
    bl_context = "object"
    bl_order = 4
    bl_options = {"DEFAULT_CLOSED"}

    @classmethod
    def poll(cls, context):
        o = context.object
        return o is not None and o.type == "MESH" and o.loco.role == "INSTANCE"

    def draw(self, context):
        lp = context.object.loco
        layout = self.layout
        layout.prop(lp, "lod_level")
        if lp.lod_level != "HD":
            layout.prop(lp, "lod_parent")
        layout.prop(lp, "lod_distance")
        layout.prop(lp, "lod_bias")
        layout.prop(lp, "lod_dist_override")
        if lp.lod_level == "HD":
            layout.operator("loco.auto_lod", icon="MOD_DECIM")


# ---------------------------------------------------------------- Scene tab

@_scene_panel("LOCO_PT_scn_problems", "Problems", 0, poll=lambda cls, ctx: bool(problem_lines()))
def LOCO_PT_scn_problems(self, context):
    col = self.layout.column(align=True)
    lines = problem_lines()
    for ln in lines[-10:]:
        col.label(text=ln, icon="ERROR")
    if len(lines) > 10:
        col.label(text=f"... {len(lines) - 10} more (Console)")
    self.layout.operator("loco.clear_problems", icon="TRASH")


@_scene_panel("LOCO_PT_scn_map", "Map", 1)
def LOCO_PT_scn_map(self, context):
    sp = context.scene.loco
    layout = self.layout
    layout.prop(sp, "map_name")
    layout.prop(sp, "export_dir")
    row = layout.row(align=True)
    row.prop(sp, "finished_look")
    row.prop(sp, "export_textures")
    layout.prop(sp, "max_texture_size")
    layout.prop(sp, "sun_angles")
    col = layout.column(align=True)
    col.prop(sp, "sun_intensity")
    col.prop(sp, "physical_sky")
    col.prop(sp, "day_cycle")
    sub = col.column(align=True)
    sub.enabled = sp.day_cycle
    sub.prop(sp, "day_hour")
    sub.prop(sp, "day_minutes")
    row = layout.row(align=True)
    row.operator("loco.export_scene", text="Export Scene", icon="EXPORT")
    row.operator("loco.import_scene", text="Import scene.json", icon="IMPORT")
    layout.operator("loco.live_reload", text="Export & Reload Game", icon="FILE_REFRESH")


@_scene_panel("LOCO_PT_scn_play", "Play & Live Sync", 2)
def LOCO_PT_scn_play(self, context):
    sp = context.scene.loco
    layout = self.layout
    running = play.running()
    row = layout.row(align=True)
    row.scale_y = 1.3
    row.operator("loco.launch_game", text="Stop (Ctrl+P)" if running else "Play (Ctrl+P)", icon="SNAP_FACE" if running else "PLAY")
    sub = row.row(align=True)
    sub.enabled = running
    sub.operator("loco.pause_game", text="", icon="PAUSE")
    row = layout.row(align=True)
    row.prop(sp, "play_spawn", text="Player Starts")
    row.prop(sp, "play_monitor")
    row = layout.row(align=True)
    row.label(text=sp.live_status, icon="LINKED" if sp.live_enabled else "UNLINKED")
    row.operator("loco.live_toggle", text="Disconnect" if sp.live_enabled else "Connect")
    row = layout.row(align=True)
    row.prop(sp, "live_pull_outgoing", text="Pull Game Edits")
    row.prop(sp, "live_sync_camera", text="Game Camera Follows View")
    layout.operator("loco.game_view_back", icon="VIEW_CAMERA")
    box = layout.box()
    box.label(text="Connection")
    box.prop(sp, "game_exe")
    row = box.row(align=True)
    row.prop(sp, "live_host")
    row.prop(sp, "live_port")


@_scene_panel("LOCO_PT_scn_light", "Light & Bake", 3)
def LOCO_PT_scn_light(self, context):
    sp = context.scene.loco
    layout = self.layout
    row = layout.row(align=True)
    row.prop(sp, "bake_quality", text="")
    row.operator("loco.bake_light", icon="RENDER_STILL")
    job = tools_panel.JOB
    if job.name:
        state = "running" if job.running() else ("done" if job.code == 0 else f"ended with {job.code}")
        layout.label(text=f"{job.name}: {state} ({time.time() - job.started:.0f} s)")
        col = layout.column(align=True)
        for ln in job.lines[-4:]:
            col.label(text=ln[:80])


@_scene_panel("LOCO_PT_scn_probes", "Probes", 4, closed=True)
def LOCO_PT_scn_probes(self, context):
    obj = context.object
    zone = obj if obj is not None and obj.loco.role == "ZONE" else None
    layout = self.layout
    if zone is None:
        layout.label(text="Select a Lighting / Fog Zone")
        return
    layout.label(text=f"Zone: {zone.loco.zone_name or zone.name}")
    layout.prop(zone.loco, "zone_probe_spacing", text="Spacing")
    layout.operator("loco.fit_probe_box", icon="LIGHTPROBE_VOLUME")
    box = props_mod._extra(zone.loco)
    if "probeMin" in box and "probeMax" in box:
        lo, hi = box["probeMin"], box["probeMax"]
        layout.label(text=f"Probe box {hi[0] - lo[0]:.1f} x {hi[1] - lo[1]:.1f} x {hi[2] - lo[2]:.1f} m")
    else:
        layout.label(text="Probe box: the zone's own box")


class LOCO_OT_fit_probe_box(bpy.types.Operator):
    bl_idname = "loco.fit_probe_box"
    bl_label = "Fit Probe Box to Zone"
    bl_description = "Set the zone's light probe box (probeMin / probeMax) to the zone's box"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.object is not None and context.object.loco.role == "ZONE"

    @safe_execute
    def execute(self, context):
        from .exporter import _world_bounds_game

        zone = context.object
        lo, hi = _world_bounds_game(zone)
        props_mod._put(zone.loco, "probeMin", [round(float(v), 4) for v in lo])
        props_mod._put(zone.loco, "probeMax", [round(float(v), 4) for v in hi])
        return {"FINISHED"}


@_scene_panel("LOCO_PT_scn_lod", "LOD & Impostors", 5, closed=True)
def LOCO_PT_scn_lod(self, context):
    layout = self.layout
    layout.operator("loco.auto_lod", icon="MOD_DECIM")
    layout.label(text="LOD 35 % at 60 m, SLOD1 10 % at 200 m")


@_scene_panel("LOCO_PT_scn_water", "Water", 6, closed=True)
def LOCO_PT_scn_water(self, context):
    layout = self.layout
    layout.operator("loco.add_asset", text="Add Water Volume", icon="MATFLUID").asset_id = "vfx_water"


@_scene_panel("LOCO_PT_scn_ground", "Ground & Plants", 7, closed=True)
def LOCO_PT_scn_ground(self, context):
    col = self.layout.column(align=True)
    col.label(text="Plants: Project > Nature, then Place/Paint (P)")
    col.label(text="Ground cover (grass, moss): not in scene.json yet")


@_scene_panel("LOCO_PT_scn_nav", "Police Navmesh & Cover", 8, closed=True)
def LOCO_PT_scn_nav(self, context):
    sp = context.scene.loco
    layout = self.layout
    row = layout.row(align=True)
    row.operator("loco.pull_nav", icon="MOD_LATTICE")
    row.prop(sp, "nav_cell")
    from . import overlay

    if overlay.NAV["cells"] or overlay.NAV["cover"]:
        layout.label(text=f"{len(overlay.NAV['cells'])} walkable cells, {len(overlay.NAV['cover'])} cover points")
    layout.label(text="Only Primitive Boxes make the police navmesh; mesh floors do not", icon="INFO")


SPAWN_ROLES = ("PLAYER_SPAWN", "NPC_SPAWN", "CAR_SPAWN", "MARKER")


@_scene_panel("LOCO_PT_scn_spawns", "Spawns", 9)
def LOCO_PT_scn_spawns(self, context):
    layout = self.layout
    row = layout.row(align=True)
    for aid, label in (("player_spawn", "Player"), ("npc_idle", "NPC"), ("hatchback", "Car"), ("marker", "Marker")):
        row.operator("loco.add_asset", text=label, icon="ADD").asset_id = aid
    col = layout.column(align=True)
    spawns = [o for o in context.scene.objects if o.type != "LIGHT" and o.loco.role in SPAWN_ROLES]
    for o in spawns[:30]:
        r = col.row(align=True)
        r.label(text=o.name)
        extra = o.loco.npc_behaviour if o.loco.role == "NPC_SPAWN" else (o.loco.car_model if o.loco.role == "CAR_SPAWN" else "")
        r.label(text=f"{ROLE_LABEL.get(o.loco.role, o.loco.role)} {extra}".strip())
        r.operator("loco.focus_object", text="", icon="VIEWZOOM").name = o.name
    if len(spawns) > 30:
        col.label(text=f"... {len(spawns) - 30} more")


@_scene_panel("LOCO_PT_scn_tools", "Maps & Add-on", 10, closed=True)
def LOCO_PT_scn_tools(self, context):
    from . import keymap

    layout = self.layout
    row = layout.row(align=True)
    row.operator("loco.open_test_level", icon="FILE_FOLDER")
    row.operator("loco.reload_addon", icon="FILE_REFRESH")
    on = keymap.unity_keys_enabled()
    layout.operator("loco.toggle_unity_keys", text="Unity Shortcuts: ON" if on else "Unity Shortcuts: OFF",
                    icon="CHECKBOX_HLT" if on else "CHECKBOX_DEHLT", depress=on)


class LOCO_OT_focus_object(bpy.types.Operator):
    bl_idname = "loco.focus_object"
    bl_label = "Go To"
    bl_description = "Select this object and frame it in the Scene view"

    name: bpy.props.StringProperty()

    def execute(self, context):
        obj = context.scene.objects.get(self.name)
        if obj is None:
            return {"CANCELLED"}
        for o in context.selected_objects:
            o.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
        for area in context.screen.areas if context.screen else []:
            if area.type == "VIEW_3D":
                region = next(r for r in area.regions if r.type == "WINDOW")
                with context.temp_override(area=area, region=region):
                    bpy.ops.view3d.view_selected()
                break
        return {"FINISHED"}


CLASSES = (
    LOCO_PT_insp_entity,
    LOCO_PT_insp_transform,
    LOCO_PT_insp_role,
    LOCO_PT_insp_collision,
    LOCO_PT_insp_lod,
    LOCO_PT_scn_problems,
    LOCO_PT_scn_map,
    LOCO_PT_scn_play,
    LOCO_PT_scn_light,
    LOCO_PT_scn_probes,
    LOCO_PT_scn_lod,
    LOCO_PT_scn_water,
    LOCO_PT_scn_ground,
    LOCO_PT_scn_nav,
    LOCO_PT_scn_spawns,
    LOCO_PT_scn_tools,
    LOCO_OT_focus_object,
    LOCO_OT_fit_probe_box,
)


def register():
    for c in CLASSES:
        bpy.utils.register_class(c)


def unregister():
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)

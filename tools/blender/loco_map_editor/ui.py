"""Blender 5.3 N-Panel UI and operators for the LocoLab Map Editor (Asset Browser + REX + MapLiveEdit)."""

from pathlib import Path

import bpy
from bpy_extras.io_utils import ImportHelper

from . import assets_browser, exporter, importer, live_edit, play, thumb_render, thumbs
from .props import ensure_guid, new_guid
from .util import clear_problems, problem_lines, reload_addon_modules, safe_execute

GRID_PAGE_SIZE = 12


class LOCO_OT_refresh_assets(bpy.types.Operator):
    bl_idname = "loco.refresh_assets"
    bl_label = "Scan Assets & Thumbs"
    bl_description = "Scan all project assets (Props, Weapons, Vehicles, Nature, Architecture, NPCs, FBX) and generate 3D thumbnails"

    force_thumbs: bpy.props.BoolProperty(name="Force Rebuild Thumbs", default=False)

    @safe_execute
    def execute(self, context):
        thumbs.clear_preview_cache()
        count = assets_browser.scan_project_assets(context.scene, build_thumbs=True, force_thumbs=self.force_thumbs)
        context.scene.loco.asset_page = 0
        rendering = thumb_render.start_background(assets_browser.find_project_root(context.scene), force=self.force_thumbs)
        self.report({"INFO"}, f"Catalog ready: {count} project assets indexed" + ("; thumbnails rendering in the background" if rendering else ""))
        return {"FINISHED"}


class LOCO_OT_render_fbx_thumb(bpy.types.Operator):
    bl_idname = "loco.render_fbx_thumb"
    bl_label = "Render 3D Preview"
    bl_description = "Import this FBX temporarily to generate its cached 3D thumbnail"

    asset_index: bpy.props.IntProperty(default=-1)

    @safe_execute
    def execute(self, context):
        scene = context.scene
        idx = self.asset_index if self.asset_index >= 0 else scene.loco.asset_index
        if idx < 0 or idx >= len(scene.loco_assets):
            return {"CANCELLED"}
        item = scene.loco_assets[idx]
        root = assets_browser.find_project_root(scene)
        if not thumb_render.start_background(root, ids=[item.asset_id], force=True):
            self.report({"INFO"}, "Thumbnails are already rendering; this one comes with them")
            return {"FINISHED"}
        self.report({"INFO"}, f"Rendering the thumbnail of {item.label} in the background")
        return {"FINISHED"}


class LOCO_OT_place_asset(bpy.types.Operator):
    bl_idname = "loco.place_asset"
    bl_label = "Place at 3D Cursor"
    bl_description = "Spawn this asset at the 3D cursor in the scene (auto-syncs to loco_lab if Live Edit is active)"

    asset_index: bpy.props.IntProperty(default=-1)

    @safe_execute
    def execute(self, context):
        scene = context.scene
        idx = self.asset_index if self.asset_index >= 0 else scene.loco.asset_index
        if idx < 0 or idx >= len(scene.loco_assets):
            self.report({"WARNING"}, "No asset selected")
            return {"CANCELLED"}
        scene.loco.asset_index = idx
        item = scene.loco_assets[idx]
        obj = assets_browser.place_asset(context, item)
        if obj is None:
            self.report({"WARNING"}, f"Could not place {item.label}")
            return {"CANCELLED"}

        # With live sync on, the next tick sends it (in place, or by a reload for spawn roles).
        self.report({"INFO"}, f"Placed {obj.name} ({obj.loco.role})")
        return {"FINISHED"}


class LOCO_OT_asset_page(bpy.types.Operator):
    bl_idname = "loco.asset_page"
    bl_label = "Change Page"
    bl_description = "Navigate Asset Browser thumbnail grid pages"

    delta: bpy.props.IntProperty(default=1)

    @safe_execute
    def execute(self, context):
        scene = context.scene
        indices = assets_browser.filtered_asset_indices(scene)
        max_page = max(0, (len(indices) - 1) // GRID_PAGE_SIZE)
        scene.loco.asset_page = max(0, min(max_page, scene.loco.asset_page + self.delta))
        return {"FINISHED"}


class LOCO_UL_assets(bpy.types.UIList):
    bl_idname = "LOCO_UL_assets"

    def filter_items(self, context, data, propname):
        items = getattr(data, propname)
        scene = context.scene
        cat = scene.loco.asset_category
        q = scene.loco.asset_search.strip().lower()
        flags = []
        for it in items:
            ok = (cat == "ALL" or it.category == cat)
            if ok and q:
                hay = f"{it.label} {it.asset_id} {it.category} {it.kind}".lower()
                ok = q in hay
            flags.append(self.bitflag_filter_item if ok else 0)
        return flags, []

    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        root = assets_browser.find_project_root(context.scene)
        icon_id = thumbs.get_asset_icon_id(root, item)
        row = layout.row(align=True)
        if icon_id:
            row.label(text=item.label, icon_value=icon_id)
        else:
            row.label(text=item.label, icon=item.icon or "OBJECT_DATA")
        sub = row.row()
        sub.alignment = "RIGHT"
        sub.scale_x = 0.7
        sub.label(text=item.category)


class LOCO_OT_upgrade_real_models(bpy.types.Operator):
    bl_idname = "loco.upgrade_real_models"
    bl_label = "Upgrade to Real 3D Models"
    bl_description = "Replace boxy Car, NPC, PlayerSpawn, and Nature proxies in this scene with the real 3D game models"

    @safe_execute
    def execute(self, context):
        res = assets_browser.upgrade_scene_proxies_to_real(context.scene)
        self.report({"INFO"}, f"Upgraded to real 3D models: {res['cars']} cars, {res['npcs']} characters, {res['plants']} plants")
        return {"FINISHED"}


class LOCO_OT_export_scene(bpy.types.Operator):
    bl_idname = "loco.export_scene"
    bl_label = "Export Scene (REX)"
    bl_description = "Export scene.json + .wmesh meshes + textures for LocoLab"

    @safe_execute
    def execute(self, context):
        scene = context.scene
        res = exporter.export_scene(scene, scene.loco.export_dir)
        msg = (
            f"Exported {res['instances']} insts, {res['boxes']} boxes, {res['cars']} cars, "
            f"{res['props']} props, {res['npcs']} npcs in {res['seconds']}s"
        )
        self.report({"INFO"}, msg)
        if scene.loco.live_enabled:
            try:
                live_edit.trigger_reload(scene, keep_player=True)
            except Exception as exc:
                self.report({"WARNING"}, f"Exported OK, live reload failed: {exc}")
        return {"FINISHED"}


class LOCO_OT_import_scene(bpy.types.Operator, ImportHelper):
    bl_idname = "loco.import_scene"
    bl_label = "Import scene.json"
    bl_description = "Import a LocoLab scene.json into organized Blender Collections"

    filename_ext = ".json"
    filter_glob: bpy.props.StringProperty(default="*.json", options={"HIDDEN"})
    clear_scene: bpy.props.BoolProperty(name="Clear Current Scene", default=True)

    @safe_execute
    def execute(self, context):
        res = importer.import_scene_json_to_blender(context.scene, self.filepath, clear_scene=self.clear_scene)
        assets_browser.scan_project_assets(bpy.context.scene, build_thumbs=True)
        from . import editor_layout

        editor_layout.open_after_import(context)
        self.report(
            {"INFO"},
            f"Imported '{res['map_name']}': {res['boxes']} boxes, {res['instances']} insts, "
            f"{res['cars']} cars, {res['props']} props, {res['npcs']} npcs",
        )
        return {"FINISHED"}


class LOCO_OT_new_guid(bpy.types.Operator):
    bl_idname = "loco.new_guid"
    bl_label = "Regenerate GUID"
    bl_description = "Assign a fresh persistent UUID to the active object"

    @safe_execute
    def execute(self, context):
        obj = context.active_object
        if obj:
            obj.loco.guid = new_guid()
        return {"FINISHED"}


class LOCO_OT_create_milo_room(bpy.types.Operator):
    bl_idname = "loco.create_milo_room"
    bl_label = "Add MILO Room"
    bl_description = "Create a wireframe bounding volume tagged as a MILO Room"

    @safe_execute
    def execute(self, context):
        bpy.ops.mesh.primitive_cube_add(size=6.0, location=context.scene.cursor.location)
        obj = context.active_object
        obj.name = "Room_New"
        obj.display_type = "WIRE"
        obj.hide_render = True
        obj.loco.role = "ROOM"
        obj.loco.interior_name = "Interior_01"
        obj.loco.room_name = obj.name
        ensure_guid(obj)
        return {"FINISHED"}


class LOCO_OT_create_milo_portal(bpy.types.Operator):
    bl_idname = "loco.create_milo_portal"
    bl_label = "Add MILO Portal"
    bl_description = "Create a 4-vertex portal quad linking two MILO rooms (or exterior)"

    @safe_execute
    def execute(self, context):
        bpy.ops.mesh.primitive_plane_add(size=2.2, location=context.scene.cursor.location, rotation=(1.5707963, 0.0, 0.0))
        obj = context.active_object
        obj.name = "Portal_New"
        obj.display_type = "WIRE"
        obj.hide_render = True
        obj.loco.role = "PORTAL"
        obj.loco.interior_name = "Interior_01"
        ensure_guid(obj)
        return {"FINISHED"}


class LOCO_OT_create_lod_proxy(bpy.types.Operator):
    bl_idname = "loco.create_lod_proxy"
    bl_label = "Create Decimated LOD Child"
    bl_description = "Duplicate the active HD mesh with a Decimate modifier linked as a LOD child"

    ratio: bpy.props.FloatProperty(name="Ratio", default=0.35, min=0.02, max=0.95)
    level: bpy.props.StringProperty(name="Level", default="LOD")

    @safe_execute
    def execute(self, context):
        src = context.active_object
        if not src or src.type != "MESH":
            self.report({"WARNING"}, "Select an HD mesh object first")
            return {"CANCELLED"}
        dup = src.copy()
        dup.data = src.data.copy()
        dup.name = f"{src.name}_{self.level}"
        context.collection.objects.link(dup)
        dup.loco.guid = new_guid()
        dup.loco.role = "INSTANCE"
        dup.loco.lod_level = self.level
        dup.loco.lod_parent = src
        dup.parent = src
        dup.matrix_parent_inverse = src.matrix_world.inverted()
        dup.hide_viewport = True
        mod = dup.modifiers.new(name="LocoLODDecimate", type="DECIMATE")
        mod.ratio = self.ratio
        self.report({"INFO"}, f"Created {dup.name} (ratio {self.ratio:.2f})")
        return {"FINISHED"}


class LOCO_OT_live_toggle(bpy.types.Operator):
    bl_idname = "loco.live_toggle"
    bl_label = "Connect / Disconnect Live Edit"
    bl_description = "Connect Blender to a running loco_lab dev server on port 7890"

    @safe_execute
    def execute(self, context):
        scene = context.scene
        if scene.loco.live_enabled:
            live_edit.stop_live_edit(scene)
            self.report({"INFO"}, "MapLiveEdit disconnected")
        else:
            live_edit.start_live_edit(scene)
            self.report({"INFO"}, f"Live sync on; connects to {scene.loco.live_host}:{scene.loco.live_port} when the game answers")
        return {"FINISHED"}


class LOCO_OT_live_reload(bpy.types.Operator):
    bl_idname = "loco.live_reload"
    bl_label = "Export & Reload Game"
    bl_description = "Export scene.json and ask loco_lab to hot-reload keeping player position"

    @safe_execute
    def execute(self, context):
        exporter.export_scene(context.scene, context.scene.loco.export_dir)
        live_edit.trigger_reload(context.scene, keep_player=True)
        self.report({"INFO"}, "Exported; the game reloads the map")
        return {"FINISHED"}


class LOCO_OT_launch_game(bpy.types.Operator):
    bl_idname = "loco.launch_game"
    bl_label = "Play / Stop"
    bl_description = "Export what changed and play this map in loco_lab (live sync on); stops the game when it runs"

    spawn: bpy.props.StringProperty(default="")

    @safe_execute
    def execute(self, context):
        scene = context.scene
        if play.running():
            self.report({"INFO"}, play.stop(scene))
            return {"FINISHED"}
        ok, msg = play.start(scene, context, self.spawn)
        self.report({"INFO"} if ok else {"ERROR"}, msg)
        return {"FINISHED"} if ok else {"CANCELLED"}


class LOCO_OT_pause_game(bpy.types.Operator):
    bl_idname = "loco.pause_game"
    bl_label = "Pause / Resume Game"
    bl_description = "Pause or resume the running game"

    @safe_execute
    def execute(self, context):
        self.report({"INFO"}, play.toggle_pause(context.scene))
        return {"FINISHED"}


class LOCO_OT_game_view_back(bpy.types.Operator):
    bl_idname = "loco.game_view_back"
    bl_label = "Bring Game View Back"
    bl_description = "Put the viewport where the game camera is and the 3D cursor on the player"

    @safe_execute
    def execute(self, context):
        self.report({"INFO"}, live_edit.bring_game_view_back(context.scene, context))
        return {"FINISHED"}


class LOCO_OT_clear_problems(bpy.types.Operator):
    bl_idname = "loco.clear_problems"
    bl_label = "Clear Problems"
    bl_description = "Empty the problem list"

    def execute(self, context):
        clear_problems()
        return {"FINISHED"}


class LOCO_OT_reload_addon(bpy.types.Operator):
    bl_idname = "loco.reload_addon"
    bl_label = "Reload Add-on"
    bl_description = "Re-read the add-on's files from disk (after editing them) without restarting Blender"

    def execute(self, context):
        bpy.app.timers.register(_deferred_reload, first_interval=0.05)
        return {"FINISHED"}


def _deferred_reload():
    import importlib
    import sys

    try:
        pkg = sys.modules.get(__package__)
        pkg.unregister()
        reload_addon_modules(__package__)
        importlib.import_module(__package__).register()
        print("## loco_map_editor: reloaded", flush=True)
    except Exception as exc:
        print(f"## loco_map_editor: reload failed: {exc}", flush=True)
    return None


# ------------------------------------------------------------------
# Panels (N-Panel > LocoLab)
# ------------------------------------------------------------------

class LOCO_PT_asset_browser(bpy.types.Panel):
    bl_label = "Asset Browser (Place Actors)"
    bl_idname = "LOCO_PT_asset_browser"
    bl_order = 1
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "LocoLab"

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        sp = scene.loco

        if len(scene.loco_assets) == 0:
            layout.label(text="Project catalog not loaded yet.", icon="INFO")
            layout.operator("loco.refresh_assets", text="Load Project Assets & 3D Thumbs", icon="ASSET_MANAGER")
            return

        # Top bar: Category + Refresh
        row = layout.row(align=True)
        row.prop(sp, "asset_category", text="")
        row.operator("loco.refresh_assets", text="", icon="FILE_REFRESH").force_thumbs = False
        row.operator("loco.refresh_assets", text="", icon="RENDER_STILL").force_thumbs = True

        # Search + View toggle
        row = layout.row(align=True)
        row.prop(sp, "asset_search", text="", icon="VIEWZOOM")
        row.prop(sp, "asset_view_mode", expand=True, icon_only=True)

        indices = assets_browser.filtered_asset_indices(scene)
        root = assets_browser.find_project_root(scene)

        if not indices:
            layout.label(text="No assets match filter.", icon="VIEWZOOM")
            return

        if sp.asset_view_mode == "GRID":
            total_pages = max(1, (len(indices) + GRID_PAGE_SIZE - 1) // GRID_PAGE_SIZE)
            page = max(0, min(total_pages - 1, sp.asset_page))
            start = page * GRID_PAGE_SIZE
            page_indices = indices[start : start + GRID_PAGE_SIZE]

            # Pagination bar
            nav = layout.row(align=True)
            nav.label(text=f"{len(indices)} assets (p. {page + 1}/{total_pages})")
            if total_pages > 1:
                op_prev = nav.operator("loco.asset_page", text="", icon="TRIA_LEFT")
                op_prev.delta = -1
                op_next = nav.operator("loco.asset_page", text="", icon="TRIA_RIGHT")
                op_next.delta = 1

            grid = layout.grid_flow(row_major=True, columns=2, even_columns=True, even_rows=True)
            for idx in page_indices:
                it = scene.loco_assets[idx]
                card = grid.box()
                icon_id = thumbs.get_asset_icon_id(root, it)
                if icon_id:
                    card.template_icon(icon_value=icon_id, scale=4.2)
                else:
                    sub = card.row()
                    sub.alignment = "CENTER"
                    sub.label(text="", icon=it.icon or "FILE_3D")
                short = it.label if len(it.label) <= 18 else it.label[:16] + ".."
                act_row = card.row(align=True)
                op = act_row.operator("loco.place_asset", text=short)
                op.asset_index = idx
                if it.kind == "fbx" and not icon_id:
                    rop = act_row.operator("loco.render_fbx_thumb", text="", icon="RENDER_STILL")
                    rop.asset_index = idx
        else:
            layout.template_list("LOCO_UL_assets", "", scene, "loco_assets", sp, "asset_index", rows=7)
            if 0 <= sp.asset_index < len(scene.loco_assets):
                it = scene.loco_assets[sp.asset_index]
                preview_box = layout.box()
                row = preview_box.row(align=False)
                icon_id = thumbs.get_asset_icon_id(root, it)
                if icon_id:
                    row.template_icon(icon_value=icon_id, scale=5.0)
                col = row.column(align=True)
                col.label(text=it.label)
                col.label(text=f"{it.category} / {it.kind}")
                if it.path:
                    col.label(text=Path(it.path).name)
                op = col.operator("loco.place_asset", text="Place at Cursor", icon="ADD")
                op.asset_index = sp.asset_index
                if it.kind == "fbx" and not icon_id:
                    rop = col.operator("loco.render_fbx_thumb", text="Render 3D Thumb", icon="RENDER_STILL")
                    rop.asset_index = sp.asset_index

        opt = layout.row(align=True)
        opt.prop(sp, "asset_snap_floor", text="Snap Floor")
        opt.prop(sp, "asset_auto_live_reload", text="Live Spawn")


class LOCO_PT_live_edit(bpy.types.Panel):
    bl_label = "Play & Live Sync"
    bl_idname = "LOCO_PT_live_edit"
    bl_order = 3
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "LocoLab"

    def draw(self, context):
        layout = self.layout
        sp = context.scene.loco
        running = play.running()
        row = layout.row(align=True)
        row.scale_y = 1.4
        row.operator("loco.launch_game", text="Stop (Ctrl+P)" if running else "Play (Ctrl+P)", icon="SNAP_FACE" if running else "PLAY")
        sub = row.row(align=True)
        sub.enabled = running
        sub.operator("loco.pause_game", text="", icon="PAUSE")
        row = layout.row(align=True)
        row.prop(sp, "play_spawn", text="")
        row.prop(sp, "play_monitor")
        layout.label(text=sp.live_status, icon="LINKED" if sp.live_enabled else "UNLINKED")
        row = layout.row(align=True)
        label = "Disconnect" if sp.live_enabled else "Connect to Running Game"
        row.operator("loco.live_toggle", text=label, icon="CANCEL" if sp.live_enabled else "PLUGIN")
        row = layout.row(align=True)
        row.prop(sp, "live_sync_camera", text="Game Camera Follows View")
        row = layout.row(align=True)
        row.prop(sp, "live_pull_outgoing", text="Pull Game Edits")
        row.prop(sp, "asset_auto_live_reload", text="Reload on Spawn Edits")
        row = layout.row(align=True)
        row.operator("loco.live_reload", icon="FILE_REFRESH", text="Export & Reload")
        row.operator("loco.game_view_back", icon="VIEW_CAMERA", text="Game View Back")
        box = layout.box()
        box.prop(sp, "game_exe")
        row = box.row(align=True)
        row.prop(sp, "live_host", text="")
        row.prop(sp, "live_port", text="")


class LOCO_PT_scene(bpy.types.Panel):
    bl_label = "LocoLab Map (REX)"
    bl_idname = "LOCO_PT_scene"
    bl_order = 9
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "LocoLab"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        layout = self.layout
        sp = context.scene.loco
        layout.prop(sp, "map_name")
        layout.prop(sp, "export_dir")
        layout.prop(sp, "project_root")
        layout.prop(sp, "finished_look")
        layout.prop(sp, "export_textures")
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
        layout.separator()
        row = layout.row(align=True)
        row.operator("loco.export_scene", icon="EXPORT")
        row.operator("loco.import_scene", icon="IMPORT")
        layout.operator("loco.upgrade_real_models", icon="MESH_MONKEY")

        box = layout.box()
        box.label(text="MILO Interior Helpers", icon="HOME")
        row = box.row(align=True)
        row.operator("loco.create_milo_room", icon="CUBE")
        row.operator("loco.create_milo_portal", icon="MESH_PLANE")


class LOCO_PT_object(bpy.types.Panel):
    bl_label = "Selected Object"
    bl_idname = "LOCO_PT_object"
    bl_order = 4
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "LocoLab"

    def draw(self, context):
        layout = self.layout
        obj = context.active_object
        if obj is None:
            layout.label(text="No active object")
            return
        lp = obj.loco
        row = layout.row(align=True)
        row.prop(lp, "guid")
        row.operator("loco.new_guid", text="", icon="FILE_REFRESH")

        if obj.type == "LIGHT":
            layout.prop(lp, "light_range")
            layout.prop(lp, "light_haze")
            layout.prop(lp, "light_intensity_override")
            return

        layout.prop(lp, "role")
        if lp.role == "INSTANCE":
            layout.prop(lp, "archetype_id")
            if obj.library or (obj.data and getattr(obj.data, "library", None)):
                lib = (obj.library or obj.data.library).filepath
                layout.label(text=f"XRef: {lib}", icon="LINKED")
            layout.prop(lp, "lod_level")
            if lp.lod_level != "HD":
                layout.prop(lp, "lod_parent")
            else:
                op = layout.operator("loco.create_lod_proxy", icon="MOD_DECIM")
                op.level = "LOD"
                op.ratio = 0.35
            layout.prop(lp, "lod_distance")
            layout.prop(lp, "lod_bias")
            layout.prop(lp, "lod_dist_override")
            layout.prop(lp, "collider")
            layout.prop(lp, "surface")
            layout.prop(lp, "room_name")
            row = layout.row(align=True)
            row.prop(lp, "collide")
            row.prop(lp, "climbable")
            row.prop(lp, "cast_shadows")
        elif lp.role == "BOX":
            layout.prop(obj, "color", text="Colour")
            layout.prop(lp, "box_shape")
            layout.prop(lp, "surface")
            row = layout.row(align=True)
            row.prop(lp, "collide")
            row.prop(lp, "climbable")
            row.prop(lp, "box_walkway")
            row = layout.row(align=True)
            row.prop(lp, "box_glass")
            row.prop(lp, "box_shade")
            layout.prop(lp, "box_friction")
            layout.prop(lp, "box_bevel")
            layout.prop(lp, "box_glow")
            row = layout.row(align=True)
            row.prop(lp, "box_metallic")
            row.prop(lp, "box_roughness")
        elif lp.role == "ROOM":
            layout.prop(lp, "interior_name")
            layout.prop(lp, "room_name")
            layout.prop(lp, "timecycle")
        elif lp.role == "PORTAL":
            layout.prop(lp, "interior_name")
            layout.prop(lp, "portal_room_a")
            layout.prop(lp, "portal_room_b")
            layout.prop(lp, "portal_fade")
            row = layout.row(align=True)
            row.prop(lp, "portal_enabled")
            row.prop(lp, "portal_one_way")
        elif lp.role == "PANEL":
            layout.prop(lp, "panel_kind")
            layout.prop(lp, "panel_held")
            layout.prop(lp, "panel_color")
            layout.prop(lp, "panel_strength")
        elif lp.role == "CAR_SPAWN":
            layout.prop(lp, "car_model")
            layout.prop(lp, "car_driver")
            layout.prop(lp, "car_use_paint")
            if lp.car_use_paint:
                layout.prop(lp, "car_paint")
        elif lp.role == "NPC_SPAWN":
            layout.prop(lp, "npc_behaviour")
            layout.prop(lp, "npc_weapon")
            layout.prop(lp, "npc_tint")
            layout.prop(lp, "npc_immortal")
            layout.prop(lp, "npc_waypoints_json")
        elif lp.role == "PROP_SPAWN":
            layout.prop(lp, "prop_preset")
        elif lp.role == "PLANT":
            layout.prop(lp, "plant_role")
            layout.prop(lp, "plant_variant")
            layout.prop(lp, "cast_shadows")
        elif lp.role == "TELEPORT_PAD":
            layout.prop(lp, "marker_name")
            layout.prop(lp, "portal_target")
            layout.prop(lp, "portal_radius")
        elif lp.role == "ZONE":
            layout.prop(lp, "zone_name")
            row = layout.row(align=True)
            row.prop(lp, "zone_night")
            row.prop(lp, "zone_bands")
            row.prop(lp, "zone_open_sky")
            layout.prop(lp, "zone_ambient")
        elif lp.role == "CLOUD":
            layout.prop(lp, "cloud_bank")
            layout.prop(lp, "cloud_coverage")
            layout.prop(lp, "cloud_density")
            layout.prop(lp, "cloud_billow")
            layout.prop(lp, "cloud_wind")
            layout.prop(lp, "cloud_seed")
        elif lp.role == "MARKER":
            layout.prop(lp, "marker_name")
        elif lp.role == "LABEL":
            layout.prop(lp, "label_text")


class LOCO_PT_problems(bpy.types.Panel):
    bl_label = "Problems"
    bl_idname = "LOCO_PT_problems"
    bl_order = 0
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "LocoLab"

    @classmethod
    def poll(cls, context):
        return bool(problem_lines())

    def draw_header(self, context):
        self.layout.label(text="", icon="ERROR")

    def draw(self, context):
        layout = self.layout
        lines = problem_lines()
        col = layout.column(align=True)
        for ln in lines[-12:]:
            col.label(text=ln)
        if len(lines) > 12:
            col.label(text=f"... {len(lines) - 12} more (see the system console)")
        layout.operator("loco.clear_problems", icon="TRASH")


CLASSES = (
    LOCO_OT_clear_problems,
    LOCO_OT_reload_addon,
    LOCO_PT_problems,
    LOCO_OT_refresh_assets,
    LOCO_OT_render_fbx_thumb,
    LOCO_OT_place_asset,
    LOCO_OT_asset_page,
    LOCO_UL_assets,
    LOCO_OT_upgrade_real_models,
    LOCO_OT_export_scene,
    LOCO_OT_import_scene,
    LOCO_OT_new_guid,
    LOCO_OT_create_milo_room,
    LOCO_OT_create_milo_portal,
    LOCO_OT_create_lod_proxy,
    LOCO_OT_live_toggle,
    LOCO_OT_live_reload,
    LOCO_OT_launch_game,
    LOCO_OT_pause_game,
    LOCO_OT_game_view_back,
    LOCO_PT_asset_browser,
    LOCO_PT_live_edit,
    LOCO_PT_scene,
    LOCO_PT_object,
)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)


def unregister():
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)

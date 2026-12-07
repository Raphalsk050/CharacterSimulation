"""Generates a complete demo .blend map in Blender 5.3 and exports it via the LocoLab REX add-on.

Includes:
- Concrete plaza + walkable ramp + elevated terrace (TriangleMesh collider)
- Modular tower archetype with 3 LODs (HD, LOD, SLOD1) + Compound collider, instanced twice
- Complete walk-in 2-room MILO house ('DemoHouse'):
    * Architectural shell with solid exterior walls, roof, front doorway, front breakable glass
      window, and interior dividing wall with hallway doorway
    * MILO Room 'LivingRoom' (L-sofa, coffee table, TV stand + TV, rug, ceiling light)
    * MILO Room 'Bedroom' (double bed + pillows, nightstand, wardrobe, desk, ceiling light)
    * 3 MILO Portals (Portal_FrontDoor, Portal_FrontWindow, Portal_HallDoor)
- Box occluder, breakable glass panes, sports car spawn, and teleport markers

Usage:
    blender -b --factory-startup --python tools/blender/make_demo_map.py -- assets/maps/blender_demo
"""

import json
import math
import sys
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix

TOOLS_BLENDER = Path(__file__).resolve().parent
if str(TOOLS_BLENDER) not in sys.path:
    sys.path.insert(0, str(TOOLS_BLENDER))

import loco_map_editor
from loco_map_editor import exporter
from loco_map_editor.props import ensure_guid


def make_material(name: str, rgba, metallic: float = 0.0, roughness: float = 0.65):
    mat = bpy.data.materials.new(name=name)
    if mat.node_tree is None:
        mat.use_nodes = True
    bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Base Color"].default_value = rgba
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


def add_box(bm: bmesh.types.BMesh, x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, mat_idx: int = 0):
    """Appends an axis-aligned solid box [x0..x1] x [y0..y1] x [z0..z1] in Blender local space."""
    cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
    sx, sy, sz = x1 - x0, y1 - y0, z1 - z0
    mat = Matrix.Translation((cx, cy, cz)) @ Matrix.Diagonal((sx, sy, sz, 1.0))
    ret = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    verts = set(ret["verts"])
    for f in bm.faces:
        if all(v in verts for v in f.verts):
            f.material_index = mat_idx


def make_mesh_obj(name: str, bm: bmesh.types.BMesh, mats=None, location=(0.0, 0.0, 0.0)):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    obj.location = location
    if mats is not None:
        if isinstance(mats, (list, tuple)):
            for m in mats:
                obj.data.materials.append(m)
        else:
            obj.data.materials.append(mats)
    ensure_guid(obj)
    return obj


def build_plaza_and_ramp(mat_ground):
    """Flat concrete plaza + walkable ramp rising along -Y (game +Z) to an elevated terrace."""
    bm = bmesh.new()
    v = [
        bm.verts.new((-20.0, -20.0, 0.0)),
        bm.verts.new((20.0, -20.0, 0.0)),
        bm.verts.new((20.0, 20.0, 0.0)),
        bm.verts.new((-20.0, 20.0, 0.0)),
    ]
    bm.faces.new(v)

    # Walkable ramp: Y from -4 to -10, Z from 0 to 1.2, X in [-3, 3]
    r0 = bm.verts.new((-3.0, -4.0, 0.0))
    r1 = bm.verts.new((3.0, -4.0, 0.0))
    r2 = bm.verts.new((3.0, -10.0, 1.2))
    r3 = bm.verts.new((-3.0, -10.0, 1.2))
    bm.faces.new((r0, r3, r2, r1))

    # Upper terrace: Y from -10 to -18, Z = 1.2, X in [-4, 4]
    t0 = bm.verts.new((-4.0, -10.0, 1.2))
    t1 = bm.verts.new((4.0, -10.0, 1.2))
    t2 = bm.verts.new((4.0, -18.0, 1.2))
    t3 = bm.verts.new((-4.0, -18.0, 1.2))
    bm.faces.new((t0, t3, t2, t1))

    obj = make_mesh_obj("PlazaAndRamp", bm, mat_ground)
    obj.loco.role = "INSTANCE"
    obj.loco.archetype_id = "plaza_ramp"
    obj.loco.collider = "MESH"
    obj.loco.surface = "concrete"
    obj.loco.lod_distance = 250.0
    return obj


def build_tower_archetype_with_lods(mat_wall, mat_trim):
    """Modular tower with 3 LODs (HD, LOD, SLOD1) + Compound collider, instanced twice."""
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(10.0, -6.0, 0.0))
    tower_hd = bpy.context.active_object
    tower_hd.name = "ModularTower_A"
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co.x *= 4.0
        v.co.y *= 4.0
        v.co.z = (v.co.z + 0.5) * 8.0
    bmesh.ops.bevel(bm, geom=list(bm.edges), offset=0.18, segments=2, affect="EDGES")
    bm.to_mesh(tower_hd.data)
    bm.free()
    tower_hd.data.name = "ModularTower"
    tower_hd.data.materials.append(mat_wall)
    tower_hd.loco.role = "INSTANCE"
    tower_hd.loco.archetype_id = "modular_tower"
    tower_hd.loco.lod_level = "HD"
    tower_hd.loco.lod_distance = 35.0
    tower_hd.loco.collider = "COMPOUND"
    tower_hd.loco.surface = "brick"
    tower_hd.loco.climbable = False
    ensure_guid(tower_hd)

    bm_lod = bmesh.new()
    bmesh.ops.create_cube(bm_lod, size=1.0)
    for v in bm_lod.verts:
        v.co.x *= 4.0
        v.co.y *= 4.0
        v.co.z = (v.co.z + 0.5) * 8.0
    tower_lod = make_mesh_obj("ModularTower_LOD", bm_lod, mat_wall, location=tower_hd.location)
    tower_lod.loco.role = "INSTANCE"
    tower_lod.loco.lod_level = "LOD"
    tower_lod.loco.lod_parent = tower_hd
    tower_lod.loco.lod_distance = 110.0
    tower_lod.parent = tower_hd
    tower_lod.matrix_parent_inverse = tower_hd.matrix_world.inverted()
    tower_lod.hide_viewport = True

    bm_slod = bmesh.new()
    bmesh.ops.create_cube(bm_slod, size=1.0)
    for v in bm_slod.verts:
        v.co.x *= 3.9
        v.co.y *= 3.9
        v.co.z = (v.co.z + 0.5) * 7.9
    tower_slod = make_mesh_obj("ModularTower_SLOD1", bm_slod, mat_trim, location=tower_hd.location)
    tower_slod.loco.role = "INSTANCE"
    tower_slod.loco.lod_level = "SLOD1"
    tower_slod.loco.lod_parent = tower_hd
    tower_slod.loco.lod_distance = 400.0
    tower_slod.parent = tower_hd
    tower_slod.matrix_parent_inverse = tower_hd.matrix_world.inverted()
    tower_slod.hide_viewport = True

    bm_col = bmesh.new()
    bmesh.ops.create_cube(bm_col, size=1.0)
    for v in bm_col.verts:
        v.co.x *= 4.0
        v.co.y *= 4.0
        v.co.z *= 8.0
    col = make_mesh_obj("ModularTower_Col0", bm_col, location=(10.0, -6.0, 4.0))
    col.display_type = "WIRE"
    col.hide_render = True
    col.loco.role = "COLLIDER"
    col.parent = tower_hd
    col.matrix_parent_inverse = tower_hd.matrix_world.inverted()

    tower_b = bpy.data.objects.new("ModularTower_B", tower_hd.data)
    bpy.context.collection.objects.link(tower_b)
    tower_b.location = (-10.0, -6.0, 0.0)
    tower_b.rotation_euler = (0.0, 0.0, math.radians(30.0))
    tower_b.loco.role = "INSTANCE"
    tower_b.loco.archetype_id = "modular_tower"
    tower_b.loco.lod_level = "HD"
    tower_b.loco.collider = "COMPOUND"
    tower_b.loco.surface = "brick"
    tower_b.loco.climbable = False
    ensure_guid(tower_b)

    return tower_hd, tower_b


def build_milo_house():
    """Complete walk-in 2-room MILO house ('DemoHouse') at Blender X [-12, -4], Y [4, 16], Z [0, 3.2].

    In LocoLab coordinates: X [-12, -4], Y [0, 3.2], Z [-16, -4].
    Front facade sits at Blender Y = 4 (game Z = -4), facing the plaza (+Z in game / -Y in Blender):
      - Front open doorway: X in [-10.8, -9.0], Z in [0.0, 2.4]  (1.8 m wide x 2.4 m tall)
      - Front window:       X in [-7.6, -5.2], Z in [0.9, 2.2]  (2.4 m wide x 1.3 m tall, breakable glass!)
    Dividing wall at Blender Y = 10 (game Z = -10):
      - Interior doorway:   X in [-10.6, -9.0], Z in [0.0, 2.3] (1.6 m wide x 2.3 m tall)
    """
    mat_ext = make_material("House_Stucco", (0.82, 0.78, 0.71, 1.0), 0.0, 0.85)
    mat_roof = make_material("House_Roof", (0.24, 0.16, 0.14, 1.0), 0.0, 0.78)
    mat_floor = make_material("House_WoodFloor", (0.48, 0.34, 0.21, 1.0), 0.0, 0.55)
    mat_sofa = make_material("House_SofaFabric", (0.18, 0.28, 0.42, 1.0), 0.0, 0.92)
    mat_wood = make_material("House_DarkWood", (0.30, 0.19, 0.11, 1.0), 0.0, 0.50)
    mat_screen = make_material("House_TvScreen", (0.04, 0.05, 0.06, 1.0), 0.15, 0.12)
    mat_rug = make_material("House_Rug", (0.62, 0.26, 0.18, 1.0), 0.0, 0.95)
    mat_sheet = make_material("House_BedSheet", (0.90, 0.89, 0.86, 1.0), 0.0, 0.88)
    mat_blanket = make_material("House_Blanket", (0.22, 0.42, 0.34, 1.0), 0.0, 0.90)

    # ------------------------------------------------------------------
    # 1. Architectural Shell (always visible exterior/shell, TriangleMesh collider)
    # Local origin at (-8.0, 10.0, 0.0) -> local X in [-4, 4], Y in [-6, 6], Z in [0, 3.2]
    # ------------------------------------------------------------------
    ox, oy = -8.0, 10.0
    t = 0.22  # wall thickness
    H = 3.2   # ceiling height

    bm_shell = bmesh.new()
    # Wood floor slab (slightly raised 4 cm above plaza)
    add_box(bm_shell, -4.0, 4.0, -6.0, 6.0, 0.0, 0.04, mat_idx=2)
    # Ceiling & overhanging roof slab
    add_box(bm_shell, -4.35, 4.35, -6.35, 6.35, H, H + 0.28, mat_idx=1)
    # Side walls (X = -4 and X = +4) and back wall (Y = +6)
    add_box(bm_shell, -4.0, -4.0 + t, -6.0, 6.0, 0.0, H, mat_idx=0)
    add_box(bm_shell, 4.0 - t, 4.0, -6.0, 6.0, 0.0, H, mat_idx=0)
    add_box(bm_shell, -4.0, 4.0, 6.0 - t, 6.0, 0.0, H, mat_idx=0)

    # Front wall (Y = -6..-6+t):
    #   Doorway at local X [-2.8, -1.0], Z [0.0, 2.4]
    #   Window  at local X [ 0.4,  2.8], Z [0.9, 2.2]
    add_box(bm_shell, -4.0, -2.8, -6.0, -6.0 + t, 0.0, H, mat_idx=0)       # left of door
    add_box(bm_shell, -2.8, -1.0, -6.0, -6.0 + t, 2.4, H, mat_idx=0)       # door lintel
    add_box(bm_shell, -1.0, 0.4, -6.0, -6.0 + t, 0.0, H, mat_idx=0)        # pillar between door & window
    add_box(bm_shell, 0.4, 2.8, -6.0, -6.0 + t, 0.0, 0.9, mat_idx=0)       # window sill wall
    add_box(bm_shell, 0.4, 2.8, -6.0, -6.0 + t, 2.2, H, mat_idx=0)         # window header
    add_box(bm_shell, 2.8, 4.0, -6.0, -6.0 + t, 0.0, H, mat_idx=0)         # right of window

    # Interior dividing wall at local Y = -0.11..0.11 (world Y = 10):
    #   Hall doorway at local X [-2.6, -1.0], Z [0.0, 2.3]
    add_box(bm_shell, -4.0, -2.6, -0.11, 0.11, 0.0, H, mat_idx=0)
    add_box(bm_shell, -2.6, -1.0, -0.11, 0.11, 2.3, H, mat_idx=0)
    add_box(bm_shell, -1.0, 4.0, -0.11, 0.11, 0.0, H, mat_idx=0)

    shell = make_mesh_obj("DemoHouse_Shell", bm_shell, [mat_ext, mat_roof, mat_floor], location=(ox, oy, 0.0))
    shell.loco.role = "INSTANCE"
    shell.loco.archetype_id = "demo_house_shell"
    shell.loco.collider = "MESH"
    shell.loco.surface = "plaster"
    shell.loco.climbable = False
    shell.loco.lod_distance = 180.0

    # Breakable glass pane in the front window (world X [-7.6, -5.2] -> center -6.4, Y = 4.11, Z = 1.55)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-6.4, 4.11, 1.55))
    win = bpy.context.active_object
    win.name = "House_FrontWindow"
    win.scale = (2.36, 0.014, 1.26)
    win.loco.role = "PANEL"
    win.loco.panel_kind = "glass"
    ensure_guid(win)

    # ------------------------------------------------------------------
    # 2. MILO Rooms (LivingRoom & Bedroom)
    # ------------------------------------------------------------------
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-8.0, 7.0, 1.6))
    r_living = bpy.context.active_object
    r_living.name = "Room_LivingRoom"
    r_living.scale = (7.8, 5.9, 3.2)
    r_living.display_type = "WIRE"
    r_living.hide_render = True
    r_living.loco.role = "ROOM"
    r_living.loco.interior_name = "DemoHouse"
    r_living.loco.room_name = "LivingRoom"
    r_living.loco.timecycle = "int_house_living"
    ensure_guid(r_living)

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-8.0, 13.0, 1.6))
    r_bed = bpy.context.active_object
    r_bed.name = "Room_Bedroom"
    r_bed.scale = (7.8, 5.9, 3.2)
    r_bed.display_type = "WIRE"
    r_bed.hide_render = True
    r_bed.loco.role = "ROOM"
    r_bed.loco.interior_name = "DemoHouse"
    r_bed.loco.room_name = "Bedroom"
    r_bed.loco.timecycle = "int_house_bedroom"
    ensure_guid(r_bed)

    # ------------------------------------------------------------------
    # 3. MILO Portals (exact openings: FrontDoor, FrontWindow, HallDoor)
    # ------------------------------------------------------------------
    def make_portal(name: str, loc, size_wh, room_a: str, room_b: str, fade: float):
        bpy.ops.mesh.primitive_plane_add(size=1.0, location=loc, rotation=(math.pi * 0.5, 0.0, 0.0))
        p = bpy.context.active_object
        p.name = name
        p.scale = (size_wh[0], size_wh[1], 1.0)
        p.display_type = "WIRE"
        p.hide_render = True
        p.loco.role = "PORTAL"
        p.loco.interior_name = "DemoHouse"
        p.loco.portal_room_a = room_a
        p.loco.portal_room_b = room_b
        p.loco.portal_fade = fade
        ensure_guid(p)
        return p

    make_portal("Portal_FrontDoor", (-9.9, 4.05, 1.2), (1.8, 2.4), "", r_living.loco.guid, 45.0)
    make_portal("Portal_FrontWindow", (-6.4, 4.05, 1.55), (2.4, 1.3), "", r_living.loco.guid, 40.0)
    make_portal("Portal_HallDoor", (-9.8, 10.0, 1.15), (1.6, 2.3), r_living.loco.guid, r_bed.loco.guid, 35.0)

    # ------------------------------------------------------------------
    # 4. Furnishing: LivingRoom (culled whenever LivingRoom is not visible through FrontDoor/FrontWindow!)
    # ------------------------------------------------------------------
    # L-Shaped Sofa (against right/dividing corner of LivingRoom)
    bm_sofa = bmesh.new()
    add_box(bm_sofa, -1.2, 1.2, -0.45, 0.45, 0.0, 0.42, mat_idx=0)    # main seat
    add_box(bm_sofa, -1.2, 1.2, 0.25, 0.45, 0.42, 0.88, mat_idx=0)    # backrest
    add_box(bm_sofa, -1.2, -1.0, -0.45, 0.45, 0.42, 0.68, mat_idx=0)  # left armrest
    add_box(bm_sofa, 0.35, 1.2, -1.45, -0.45, 0.0, 0.42, mat_idx=0)   # L chaise extension
    add_box(bm_sofa, 1.0, 1.2, -1.45, 0.45, 0.42, 0.68, mat_idx=0)    # right armrest
    sofa = make_mesh_obj("House_Sofa", bm_sofa, mat_sofa, location=(-6.0, 8.6, 0.04))
    sofa.loco.role = "INSTANCE"
    sofa.loco.archetype_id = "house_sofa"
    sofa.loco.collider = "MESH"
    sofa.loco.surface = "fabric"
    sofa.loco.room_name = r_living.loco.guid

    # Coffee Table
    bm_ct = bmesh.new()
    add_box(bm_ct, -0.65, 0.65, -0.38, 0.38, 0.38, 0.45, mat_idx=0)
    for lx in (-0.56, 0.56):
        for ly in (-0.30, 0.30):
            add_box(bm_ct, lx - 0.04, lx + 0.04, ly - 0.04, ly + 0.04, 0.0, 0.38, mat_idx=0)
    ct = make_mesh_obj("House_CoffeeTable", bm_ct, mat_wood, location=(-6.5, 6.8, 0.04))
    ct.loco.role = "INSTANCE"
    ct.loco.archetype_id = "house_coffee_table"
    ct.loco.collider = "BOX"
    ct.loco.surface = "wood"
    ct.loco.room_name = r_living.loco.guid

    # TV Stand + Flatscreen TV (facing the sofa near the window wall)
    bm_tv = bmesh.new()
    add_box(bm_tv, -0.95, 0.95, -0.25, 0.25, 0.0, 0.50, mat_idx=0)     # cabinet
    add_box(bm_tv, -0.06, 0.06, -0.08, 0.08, 0.50, 0.62, mat_idx=1)    # stand neck
    add_box(bm_tv, -0.78, 0.78, -0.04, 0.04, 0.62, 1.48, mat_idx=1)    # TV panel
    tv = make_mesh_obj("House_TvStand", bm_tv, [mat_wood, mat_screen], location=(-6.5, 5.1, 0.04))
    tv.loco.role = "INSTANCE"
    tv.loco.archetype_id = "house_tv_stand"
    tv.loco.collider = "MESH"
    tv.loco.surface = "wood"
    tv.loco.room_name = r_living.loco.guid

    # Living Room Rug (visual only, non-colliding)
    bm_rug = bmesh.new()
    add_box(bm_rug, -1.6, 1.6, -1.2, 1.2, 0.0, 0.015, mat_idx=0)
    rug = make_mesh_obj("House_Rug", bm_rug, mat_rug, location=(-6.5, 6.9, 0.04))
    rug.loco.role = "INSTANCE"
    rug.loco.archetype_id = "house_rug"
    rug.loco.collider = "NONE"
    rug.loco.collide = False
    rug.loco.cast_shadows = False
    rug.loco.surface = "fabric"
    rug.loco.room_name = r_living.loco.guid

    # ------------------------------------------------------------------
    # 5. Furnishing: Bedroom (culled until Portal_HallDoor is visible & open!)
    # ------------------------------------------------------------------
    # Double Bed (frame + mattress + pillows + blanket)
    bm_bed = bmesh.new()
    add_box(bm_bed, -0.95, 0.95, -1.1, 1.1, 0.0, 0.28, mat_idx=0)       # wood frame
    add_box(bm_bed, -0.98, 0.98, 1.0, 1.12, 0.0, 1.05, mat_idx=0)       # headboard
    add_box(bm_bed, -0.90, 0.90, -1.04, 0.98, 0.28, 0.52, mat_idx=1)    # mattress
    add_box(bm_bed, -0.92, 0.92, -1.06, 0.35, 0.30, 0.55, mat_idx=2)    # blanket
    add_box(bm_bed, -0.78, -0.10, 0.50, 0.92, 0.52, 0.66, mat_idx=1)    # left pillow
    add_box(bm_bed, 0.10, 0.78, 0.50, 0.92, 0.52, 0.66, mat_idx=1)      # right pillow
    bed = make_mesh_obj("House_Bed", bm_bed, [mat_wood, mat_sheet, mat_blanket], location=(-6.5, 14.3, 0.04))
    bed.loco.role = "INSTANCE"
    bed.loco.archetype_id = "house_bed"
    bed.loco.collider = "MESH"
    bed.loco.surface = "fabric"
    bed.loco.room_name = r_bed.loco.guid

    # Nightstand beside bed
    bm_ns = bmesh.new()
    add_box(bm_ns, -0.28, 0.28, -0.25, 0.25, 0.0, 0.56, mat_idx=0)
    ns = make_mesh_obj("House_Nightstand", bm_ns, mat_wood, location=(-8.1, 15.1, 0.04))
    ns.loco.role = "INSTANCE"
    ns.loco.archetype_id = "house_nightstand"
    ns.loco.collider = "BOX"
    ns.loco.surface = "wood"
    ns.loco.room_name = r_bed.loco.guid

    # Tall Wardrobe (against left bedroom wall)
    bm_wd = bmesh.new()
    add_box(bm_wd, -0.35, 0.35, -0.95, 0.95, 0.0, 2.25, mat_idx=0)
    wd = make_mesh_obj("House_Wardrobe", bm_wd, mat_wood, location=(-11.35, 13.5, 0.04))
    wd.loco.role = "INSTANCE"
    wd.loco.archetype_id = "house_wardrobe"
    wd.loco.collider = "BOX"
    wd.loco.surface = "wood"
    wd.loco.climbable = False
    wd.loco.room_name = r_bed.loco.guid

    # Office Desk (against dividing wall in bedroom)
    bm_desk = bmesh.new()
    add_box(bm_desk, -0.80, 0.80, -0.40, 0.40, 0.72, 0.78, mat_idx=0)
    add_box(bm_desk, -0.76, -0.68, -0.38, 0.38, 0.0, 0.72, mat_idx=0)
    add_box(bm_desk, 0.68, 0.76, -0.38, 0.38, 0.0, 0.72, mat_idx=0)
    add_box(bm_desk, -0.32, 0.32, -0.04, 0.04, 0.86, 1.24, mat_idx=1)   # monitor
    desk = make_mesh_obj("House_Desk", bm_desk, [mat_wood, mat_screen], location=(-6.2, 10.75, 0.04))
    desk.loco.role = "INSTANCE"
    desk.loco.archetype_id = "house_desk"
    desk.loco.collider = "MESH"
    desk.loco.surface = "wood"
    desk.loco.room_name = r_bed.loco.guid

    # Warm interior ceiling lights (one per room)
    for lname, lpos, energy in (
        ("Light_LivingRoom", (-7.8, 7.0, 2.95), 220.0),
        ("Light_Bedroom", (-7.8, 13.2, 2.95), 180.0),
    ):
        ld = bpy.data.lights.new(name=lname, type="POINT")
        ld.energy = energy
        ld.color = (1.0, 0.88, 0.70)
        lo = bpy.data.objects.new(name=lname, object_data=ld)
        bpy.context.collection.objects.link(lo)
        lo.location = lpos
        lo.loco.light_range = 9.0
        ensure_guid(lo)

    return r_living, r_bed


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    out_dir = Path(args[0]) if args else Path("assets/maps/blender_demo")
    out_dir.mkdir(parents=True, exist_ok=True)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    if not hasattr(bpy.types.Scene, "loco"):
        loco_map_editor.register()

    scene = bpy.context.scene
    scene.loco.map_name = "blender_demo"
    scene.loco.export_dir = str(out_dir.resolve())
    scene.loco.finished_look = True
    scene.loco.sun_angles = (46.0, -34.0)

    mat_ground = make_material("ConcretePlaza", (0.48, 0.49, 0.51, 1.0), 0.0, 0.82)
    mat_wall = make_material("BrickTower", (0.58, 0.30, 0.24, 1.0), 0.0, 0.78)
    mat_trim = make_material("MetalTrim", (0.35, 0.38, 0.42, 1.0), 0.7, 0.35)

    build_plaza_and_ramp(mat_ground)
    build_tower_archetype_with_lods(mat_wall, mat_trim)
    build_milo_house()

    # Box occluder inside Tower A
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(10.0, -6.0, 3.8))
    occ = bpy.context.active_object
    occ.name = "Occluder_TowerA"
    occ.scale = (3.6, 3.6, 7.6)
    occ.display_type = "WIRE"
    occ.hide_render = True
    occ.loco.role = "OCCLUDER"
    ensure_guid(occ)

    # Breakable glass pane on the upper terrace
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, -13.0, 2.2))
    glass = bpy.context.active_object
    glass.name = "Terrace_Glass"
    glass.scale = (2.4, 0.02, 2.0)
    glass.loco.role = "PANEL"
    glass.loco.panel_kind = "glass"
    ensure_guid(glass)

    # Warm point light near the ramp
    ldata = bpy.data.lights.new(name="PlazaLamp", type="POINT")
    ldata.energy = 320.0
    ldata.color = (1.0, 0.88, 0.72)
    lobj = bpy.data.objects.new(name="PlazaLamp", object_data=ldata)
    bpy.context.collection.objects.link(lobj)
    lobj.location = (0.0, -8.0, 4.5)
    lobj.loco.light_range = 16.0
    ensure_guid(lobj)

    # Player spawn on plaza facing the ramp (just 6 m from the house front door!)
    spawn = bpy.data.objects.new("PlayerSpawn", None)
    bpy.context.collection.objects.link(spawn)
    spawn.location = (0.0, 0.0, 0.05)
    spawn.loco.role = "PLAYER_SPAWN"
    ensure_guid(spawn)

    # Sports car parked on the plaza
    car = bpy.data.objects.new("CarSpawn_Sports", None)
    bpy.context.collection.objects.link(car)
    car.location = (5.5, 4.0, 0.05)
    car.loco.role = "CAR_SPAWN"
    car.loco.car_model = "sports"
    ensure_guid(car)

    # Useful teleport markers: terrace, house (outside front door), bedroom (inside bedroom)
    for mname, mloc, mrot in (
        ("terrace", (0.0, -14.0, 1.25), 0.0),
        ("house", (-9.9, 1.2, 0.05), math.pi),
        ("bedroom", (-9.5, 12.2, 0.08), math.pi),
    ):
        mk = bpy.data.objects.new(f"Marker_{mname}", None)
        bpy.context.collection.objects.link(mk)
        mk.location = mloc
        mk.rotation_euler = (0.0, 0.0, mrot)
        mk.loco.role = "MARKER"
        mk.loco.marker_name = mname
        ensure_guid(mk)

    blend_path = out_dir / "demo.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_path.resolve()))
    res = exporter.export_scene(scene, str(out_dir.resolve()))
    print(f"## DEMO MAP OK: blend={blend_path} export={json.dumps(res)}", flush=True)


if __name__ == "__main__":
    main()

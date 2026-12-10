"""Persistent GUIDs and LocoLab custom properties on Blender Objects, Collections, and Scenes."""

import uuid
import bpy
from bpy.props import (
    BoolProperty,
    CollectionProperty,
    EnumProperty,
    FloatProperty,
    FloatVectorProperty,
    IntProperty,
    PointerProperty,
    StringProperty,
)

# Zone and water settings the game reads from scene.json live in extra_json (so an import/export
# round trip keeps every key, edited or not). These fields read and write their key there; a key
# never edited stays out of the file and the game uses its own default.

def _extra(self) -> dict:
    import json

    try:
        d = json.loads(self.extra_json) if self.extra_json.strip() else {}
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


def _put(self, key, value):
    import json

    d = _extra(self)
    d[key] = value
    self.extra_json = json.dumps(d)


def _jfloat(key, default, **kw):
    def get(self):
        v = _extra(self).get(key, default)
        return float(v) if isinstance(v, (int, float)) else float(default)

    def set_(self, value):
        _put(self, key, round(float(value), 6))

    return FloatProperty(get=get, set=set_, default=default, **kw)


def _jbool(key, default, **kw):
    def get(self):
        return bool(_extra(self).get(key, default))

    def set_(self, value):
        _put(self, key, bool(value))

    return BoolProperty(get=get, set=set_, default=default, **kw)


def _jvec(key, default, **kw):
    n = len(default)

    def get(self):
        v = _extra(self).get(key, default)
        if not isinstance(v, (list, tuple)) or len(v) != n:
            v = default
        return tuple(float(x) for x in v)

    def set_(self, value):
        _put(self, key, [round(float(x), 6) for x in value])

    return FloatVectorProperty(get=get, set=set_, size=n, default=default, **kw)


ROLE_ITEMS = [
    ("INSTANCE", "Static Instance", "Exported as an archetype + GUID instance with LODs and collider"),
    ("BOX", "Primitive Box", "Exported as a LevelBox primitive (fast greybox / wall / floor / cylinder / sphere)"),
    ("COLLIDER", "Collider Proxy", "Collision proxy attached to its parent archetype (not rendered)"),
    ("OCCLUDER", "Occluder", "Visibility / shadow occluder box or mesh"),
    ("ROOM", "MILO Room", "Interior room volume (bounding box defines room membership)"),
    ("PORTAL", "MILO Portal", "4-vertex portal quad linking Room A and Room B"),
    ("PANEL", "Breakable Panel", "Procedurally fracturing glass / wood / board panel"),
    ("WATER", "Water Volume", "Water volume (uses object XY bounds and top Z as water level)"),
    ("PLAYER_SPAWN", "Player Spawn", "Player starting position and yaw"),
    ("CAR_SPAWN", "Car Spawn", "Vehicle spawn point"),
    ("NPC_SPAWN", "NPC Spawn", "NPC or police officer spawn point"),
    ("PROP_SPAWN", "Physics Prop / Weapon", "Dynamic physics prop or weapon pickup (PropLibrary)"),
    ("PLANT", "Nature Plant / Rock", "Instanced nature model from assets/nature.json (LevelPlant)"),
    ("TERRAIN", "Terrain (Landscape)", "Height-map ground shaped with the Terrain tools (LevelHeightfield)"),
    ("FOLIAGE", "Foliage (painted plants)", "Plants, rocks and grass painted on a terrain with Foliage Paint (LevelPlant, ground cover)"),
    ("TELEPORT_PAD", "Teleport Pad", "Walk-on teleport pad (LevelPortal)"),
    ("ZONE", "Lighting / Fog Zone", "Zone volume controlling lighting, sky, fog, probes & reflections"),
    ("CLOUD", "Volumetric Cloud Bank", "Volumetric cloud bank or sky cloud layer"),
    ("FIXTURE", "Interactive Fixture", "Interactive door or dispenser fixture (LevelFixture)"),
    ("DECAL", "Static Decal", "Static floor/wall decal (oil stain, skid mark, bullet mark)"),
    ("MARKER", "Teleport Marker", "Named teleport / test marker"),
    ("LABEL", "3D Label", "Floating 3D debug/station label"),
    ("IGNORE", "Ignore", "Skipped during export"),
]

LOD_ITEMS = [
    ("HD", "HD", "Highest detail mesh (close range)"),
    ("LOD", "LOD", "Medium distance LOD"),
    ("SLOD1", "SLOD1", "Super LOD 1 (district distance)"),
    ("SLOD2", "SLOD2", "Super LOD 2 (far distance)"),
    ("SLOD3", "SLOD3", "Super LOD 3 (very far)"),
    ("SLOD4", "SLOD4", "Super LOD 4 (horizon)"),
]

COLLIDER_ITEMS = [
    ("AUTO", "Auto (Mesh @hd)", "Use the HD render mesh as a static Bullet TriangleMesh collider"),
    ("MESH", "Triangle Mesh", "Static btBvhTriangleMeshShape from this object or child colliders"),
    ("BOX", "Bounding Box", "Single Bullet Box collider from mesh bounds"),
    ("COMPOUND", "Compound (Children)", "btCompoundShape built from child objects with Role=Collider"),
    ("NONE", "None", "Non-colliding visual instance"),
]

BOX_SHAPE_ITEMS = [
    ("box", "Box", "Axis-aligned / oriented box primitive"),
    ("cylinder", "Cylinder", "Vertical cylinder primitive"),
    ("sphere", "Sphere", "Sphere primitive"),
]

SURFACE_ITEMS = [
    ("concrete", "Concrete", ""),
    ("asphalt", "Asphalt", ""),
    ("brick", "Brick", ""),
    ("wood", "Wood", ""),
    ("metal", "Metal", ""),
    ("stone", "Stone", ""),
    ("plaster", "Plaster", ""),
    ("paint", "Paint", ""),
    ("floor", "Floor", ""),
    ("slab", "Slab", ""),
    ("grain", "Grain", ""),
    ("fabric", "Fabric", ""),
    ("rubber", "Rubber", ""),
    ("cast", "Cast", ""),
    ("grass", "Grass", ""),
    ("water", "Water", ""),
]

PANEL_KIND_ITEMS = [
    ("glass", "Glass", "Shattering glass pane"),
    ("wood", "Wood", "Wood planks"),
    ("board", "Board", "Plywood / chipboard"),
]

CAR_MODEL_ITEMS = [
    ("hatchback", "Hatchback", ""),
    ("sedan", "Sedan", ""),
    ("coupe", "Coupe", ""),
    ("sports", "Sports", ""),
    ("pickup", "Pickup", ""),
    ("pickup_large", "Pickup Large", ""),
    ("suv", "SUV", ""),
    ("suv_large", "SUV Large", ""),
    ("truck", "Truck", ""),
]

NPC_BEHAVIOUR_ITEMS = [
    ("idle", "Idle", ""),
    ("patrol", "Patrol", ""),
    ("talk", "Talk", ""),
    ("police", "Police", ""),
]

WEAPON_ITEMS = [
    ("none", "None", "Unarmed"),
    ("pistol", "Pistol", ""),
    ("heavy_pistol", "Heavy Pistol", ""),
    ("machine_pistol", "Machine Pistol", ""),
    ("smg", "SMG", ""),
    ("rifle", "Rifle", ""),
    ("shotgun", "Shotgun", ""),
    ("marksman", "Marksman", ""),
    ("grenade_launcher", "Grenade Launcher", ""),
    ("prop_gun", "Prop Gun", ""),
]

PROP_PRESET_ITEMS = [
    ("ball", "Ball", "Bouncy rubber ball"),
    ("can", "Can", "Metal soda can"),
    ("bottle", "Bottle", "Glass bottle"),
    ("brick", "Brick", "Heavy clay brick"),
    ("small_box", "Small Box", "One-hand cardboard box"),
    ("crate", "Crate", "Two-hand wooden crate"),
    ("big_crate", "Big Crate", "Heavy pushable crate (55 kg)"),
    ("barrel", "Barrel", "Metal oil barrel (28 kg)"),
    ("cone", "Traffic Cone", "Orange traffic cone"),
    ("mug", "Mug", "Drinkable coffee mug"),
    ("loot_bag", "Loot Bag (Duffel)", "Wearable heavy black duffel bag"),
    ("gold_bar", "Gold Bar", "High-value gold bullion"),
    ("cash", "Cash Stack", "Stack of cash"),
    ("watch", "Watch", "Luxury wristwatch"),
    ("pistol", "Weapon: Pistol", "9mm pistol pickup"),
    ("heavy_pistol", "Weapon: Heavy Pistol", "Heavy pistol pickup"),
    ("machine_pistol", "Weapon: Machine Pistol", "Machine pistol pickup"),
    ("smg", "Weapon: SMG", "Submachine gun pickup"),
    ("rifle", "Weapon: Rifle", "Assault rifle pickup"),
    ("shotgun", "Weapon: Shotgun", "Shotgun pickup"),
    ("marksman", "Weapon: Marksman", "Marksman rifle pickup"),
    ("grenade_launcher", "Weapon: Grenade Launcher", "Grenade launcher pickup"),
    ("prop_gun", "Weapon: Prop Gun", "Physics prop launcher"),
    ("custom", "Custom (JSON)", "Custom PropDef stored in Extra JSON"),
]

ASSET_CATEGORY_ITEMS = [
    ("ALL", "All", "Show all project assets"),
    ("PROPS", "Props", "Interactive physics props (PropLibrary)"),
    ("WEAPONS", "Weapons", "Weapon pickups (.wmesh)"),
    ("VEHICLES", "Vehicles", "Drivable vehicles (assets/vehicles)"),
    ("NATURE", "Nature", "Trees, shrubs, rocks & deadwood (nature.json)"),
    ("ARCH", "Architecture", "Exported map .wmesh meshes & furniture"),
    ("NPCS", "NPCs", "Bystanders, patrols, police & immortal targets"),
    ("LIGHTING", "Lights & VFX", "Point/spot lights, clouds & water"),
    ("GAMEPLAY", "MILO & Gameplay", "MILO rooms/portals, breakables, pads & markers"),
    ("PRIMITIVES", "Primitives", "Greybox floors, walls, ramps, stairs & cover"),
    ("FBX", "Source FBX", "Raw 3D FBX models under assets/source/"),
]


def new_guid() -> str:
    return str(uuid.uuid4())


def ensure_guid(obj) -> str:
    """Guarantees a persistent non-empty UUID on an object."""
    props = getattr(obj, "loco", None)
    if props is None:
        return ""
    if not props.guid:
        props.guid = new_guid()
    return props.guid


def deduplicate_guids(scene=None):
    """Assigns fresh UUIDs when Shift+D / Alt+D duplicates an object carrying an existing GUID."""
    seen = set()
    objs = scene.objects if scene else bpy.data.objects
    for obj in objs:
        props = getattr(obj, "loco", None)
        if props is None:
            continue
        if not props.guid or props.guid in seen:
            props.guid = new_guid()
        seen.add(props.guid)


class LocoAssetItem(bpy.types.PropertyGroup):
    asset_id: StringProperty(name="ID", default="")
    label: StringProperty(name="Label", default="")
    category: StringProperty(name="Category", default="PROPS")
    kind: StringProperty(name="Kind", default="")  # prop, weapon, vehicle, nature, wmesh, npc, light, gameplay, primitive, fbx
    path: StringProperty(name="Path", default="")
    meta: StringProperty(name="Meta", default="")  # compact info string or JSON payload
    icon: StringProperty(name="Icon", default="OBJECT_DATA")


def _on_car_visual_change(self, context):
    obj = getattr(self, "id_data", None)
    if obj is None or obj.loco.role != "CAR_SPAWN":
        return
    try:
        from . import assets_browser, real_models

        root = assets_browser.find_project_root(getattr(context, "scene", None))
        me, _ = real_models.load_car_mesh(root, self.car_model)
        if me is not None and obj.type == "MESH":
            if obj.data != me:
                obj.data = me
            if self.car_use_paint:
                real_models.apply_car_paint(obj, self.car_paint)
    except Exception:
        pass


def _on_npc_visual_change(self, context):
    obj = getattr(self, "id_data", None)
    if obj is None or obj.loco.role != "NPC_SPAWN":
        return
    try:
        from . import real_models

        if obj.type == "MESH" and obj.data and obj.data.name == "LocoYBotReal":
            real_models.apply_ybot_tint(obj, self.npc_tint)
    except Exception:
        pass


class LocoTerrainLayer(bpy.types.PropertyGroup):
    """One material of a terrain: a nature ground set (assets/nature.json ground.*) and its repeat."""

    role: StringProperty(name="Ground Set", default="ground.leafy_grass")
    tile: FloatProperty(name="Repeat Every (m)", default=4.0, min=0.1, max=100.0)


class LocoFoliageKind(bpy.types.PropertyGroup):
    """One kind of painted plant: a nature model (assets/nature.json model.*) and how it is laid."""

    role: StringProperty(name="Model", default="model.ground.grass_tuft")
    cover: BoolProperty(name="Ground Cover", description="Drawn as ground cover (grass, moss): by the ten thousand, thinned with distance, no shadow", default=True)
    density: FloatProperty(name="Per m²", description="Copies to a square metre the brush fills to", default=4.0, min=0.001, max=100.0)
    scale_min: FloatProperty(name="Size From", default=0.8, min=0.05, max=20.0)
    scale_max: FloatProperty(name="Size To", default=1.2, min=0.05, max=20.0)
    variants: IntProperty(name="Variants", description="How many of the model's variants to pick from (the game takes one it does not have round to one it has)", default=1, min=1, max=16)


class LocoObjectProps(bpy.types.PropertyGroup):
    guid: StringProperty(
        name="GUID",
        description="Persistent unique identifier synced between Blender and LocoLab",
        default="",
    )
    role: EnumProperty(
        name="Role",
        items=ROLE_ITEMS,
        default="INSTANCE",
    )
    archetype_id: StringProperty(
        name="Archetype ID",
        description="Override archetype name (empty = auto from mesh/library XRef name)",
        default="",
    )
    lod_level: EnumProperty(
        name="LOD Level",
        items=LOD_ITEMS,
        default="HD",
    )
    lod_parent: PointerProperty(
        name="LOD Parent (HD)",
        type=bpy.types.Object,
        description="If this object is LOD/SLOD1..4, point it to its HD master object",
    )
    lod_distance: FloatProperty(
        name="LOD Distance (m)",
        description="Max draw distance for this LOD level (0 = engine default)",
        default=0.0,
        min=0.0,
        max=10000.0,
    )
    lod_bias: FloatProperty(
        name="LOD Bias",
        description="Per-instance LOD distance multiplier",
        default=1.0,
        min=0.1,
        max=10.0,
    )
    lod_dist_override: FloatProperty(
        name="Max Distance Override",
        description="Hard cull distance override for this instance (0 = none)",
        default=0.0,
        min=0.0,
        max=10000.0,
    )
    collider: EnumProperty(
        name="Collider",
        items=COLLIDER_ITEMS,
        default="AUTO",
    )
    surface: EnumProperty(
        name="Surface",
        items=SURFACE_ITEMS,
        default="concrete",
    )
    collide: BoolProperty(name="Collide", default=True)
    climbable: BoolProperty(name="Climbable", default=True)
    cast_shadows: BoolProperty(name="Cast Shadows", default=True)

    # Primitive LevelBox fields
    box_shape: EnumProperty(name="Box Shape", items=BOX_SHAPE_ITEMS, default="box")
    box_walkway: BoolProperty(name="Walkway", default=False)
    box_friction: FloatProperty(name="Friction", default=0.9, min=0.0, max=5.0)
    box_glass: BoolProperty(name="Glass Pane", default=False)
    box_shade: BoolProperty(name="Shade Only", default=False)
    box_bevel: FloatProperty(name="Bevel (m)", default=0.0, min=0.0, max=1.0)
    box_glow: FloatVectorProperty(name="Glow (HDR)", size=3, default=(0.0, 0.0, 0.0), min=0.0, max=1000.0)
    box_metallic: FloatProperty(name="Metallic Override", default=-1.0, min=-1.0, max=1.0)
    box_roughness: FloatProperty(name="Roughness Override", default=-1.0, min=-1.0, max=1.0)
    box_clear_coat: FloatProperty(name="Clear Coat", default=0.0, min=0.0, max=1.0)
    box_clear_coat_roughness: FloatProperty(name="Clear Coat Roughness", default=0.05, min=0.0, max=1.0)
    box_anisotropy: FloatProperty(name="Anisotropy", default=0.0, min=-1.0, max=1.0)
    box_sheen: FloatVectorProperty(name="Sheen", size=3, default=(0.0, 0.0, 0.0), min=0.0, max=5.0)
    box_porosity: FloatProperty(name="Porosity", default=0.0, min=0.0, max=1.0)

    # Interior / MILO fields
    interior_name: StringProperty(
        name="Interior",
        description="MILO interior group name (shared by its rooms and portals)",
        default="",
    )
    room_name: StringProperty(
        name="Room",
        description="Room GUID or name this instance belongs to (empty = exterior)",
        default="",
    )
    portal_room_a: StringProperty(
        name="Room A",
        description="Room A name/GUID (empty or 'exterior' for outdoors)",
        default="",
    )
    portal_room_b: StringProperty(
        name="Room B",
        description="Room B name/GUID",
        default="",
    )
    portal_fade: FloatProperty(
        name="Fade Distance (m)",
        default=60.0,
        min=1.0,
        max=2000.0,
    )
    portal_enabled: BoolProperty(name="Portal Open", default=True)
    portal_one_way: BoolProperty(name="One-Way", default=False)
    timecycle: StringProperty(name="Timecycle", default="")

    # Breakable panel fields
    panel_kind: EnumProperty(name="Panel Kind", items=PANEL_KIND_ITEMS, default="glass")
    panel_held: IntProperty(name="Held Edges Mask", default=15, min=0, max=15)
    panel_color: FloatVectorProperty(name="Panel Color", size=3, subtype="COLOR", default=(0.45, 0.32, 0.2), min=0.0, max=1.0)
    panel_strength: FloatProperty(name="Strength", description="-1 = the kind's default", default=0.0, min=-1.0, max=100.0)

    # Spawn fields
    car_model: EnumProperty(name="Car Model", items=CAR_MODEL_ITEMS, default="hatchback", update=_on_car_visual_change)
    car_driver: BoolProperty(name="Has Driver", default=False)
    car_use_paint: BoolProperty(name="Custom Paint", default=False, update=_on_car_visual_change)
    car_paint: FloatVectorProperty(name="Paint Color", size=3, subtype="COLOR", default=(0.75, 0.14, 0.14), min=0.0, max=1.0, update=_on_car_visual_change)

    npc_behaviour: EnumProperty(name="NPC Behaviour", items=NPC_BEHAVIOUR_ITEMS, default="idle")
    npc_immortal: BoolProperty(name="Immortal", default=False)
    npc_weapon: EnumProperty(name="Weapon", items=WEAPON_ITEMS, default="none")
    npc_tint: FloatVectorProperty(name="Outfit Tint", size=3, subtype="COLOR", default=(0.6, 0.6, 0.6), min=0.0, max=1.0, update=_on_npc_visual_change)
    npc_waypoints_json: StringProperty(name="Waypoints JSON", default="")

    prop_preset: EnumProperty(name="Prop Preset", items=PROP_PRESET_ITEMS, default="crate")
    plant_role: StringProperty(name="Nature Role", default="model.tree.wide_1")
    # Terrain: the grid it was made as (terrain.py); not to be edited by hand.
    terrain_columns: IntProperty(name="Columns", default=0, min=0)
    terrain_rows: IntProperty(name="Rows", default=0, min=0)
    terrain_spacing: FloatProperty(name="Vertex Every (m)", default=0.5, min=0.0)
    # Its materials, the first under all; how much of each lies where: the mesh's loco_w0 / loco_w1.
    terrain_layers: CollectionProperty(type=LocoTerrainLayer)
    terrain_layer_index: IntProperty(name="Layer Painted", default=0, min=0)
    # Foliage: its kinds (the points' `kind` attribute indexes them) and the terrain it is painted on (GUID).
    foliage_kinds: CollectionProperty(type=LocoFoliageKind)
    foliage_kind_index: IntProperty(name="Kind Painted", default=0, min=0)
    foliage_ground: StringProperty(name="On Terrain", default="")
    plant_variant: IntProperty(name="Variant", default=0, min=0, max=16)

    portal_target: StringProperty(name="Destination Marker/Level", default="")
    portal_radius: FloatProperty(name="Trigger Radius (m)", default=0.55, min=0.1, max=20.0)

    zone_name: StringProperty(name="Zone Name", default="")
    zone_night: BoolProperty(name="Night Zone", default=False)
    zone_bands: BoolProperty(name="Climb Bands", default=True)
    zone_open_sky: BoolProperty(name="Open Sky", default=False)
    zone_ambient: FloatProperty(name="Ambient", default=1.0, min=0.0, max=5.0)

    # Volumetric cloud fields (Local Cloud Bank vs Sky Cloud Layer)
    cloud_bank: BoolProperty(
        name="Local Volume Bank",
        description="On = walk-in cloud volume bounded by this box; Off = infinite sky cloud layer at min.y..max.y",
        default=True,
    )
    cloud_coverage: FloatProperty(name="Coverage", default=0.95, min=0.0, max=1.0)
    cloud_density: FloatProperty(name="Density (/m)", default=0.12, min=0.0, max=2.0)
    cloud_billow: FloatProperty(name="Billow Scale (m)", default=65.0, min=2.0, max=20000.0)
    cloud_wind: FloatVectorProperty(name="Wind (X,Y,Z)", size=3, default=(0.8, 0.0, 0.3))
    cloud_seed: FloatProperty(name="Seed (-1=auto)", default=-1.0, min=-1.0, max=1000.0)

    marker_name: StringProperty(name="Marker Name", default="")
    label_text: StringProperty(name="Label Text", default="")

    # Lossless JSON payload for rich Level records (Zone extras, Cloud, Fixture, Decal, custom PropDef)
    extra_json: StringProperty(name="Extra JSON", default="")

    # Lighting / Fog Zone settings (scene.json zone keys, stored in extra_json)
    zone_probe_spacing: _jvec("probeSpacing", (0.0, 0.0, 0.0), name="Probe Spacing (m)", description="Light probe grid step in game X, Y, Z (0 = the game picks)", min=0.0, max=50.0)
    zone_light_texel: _jfloat("lightTexel", 0.0, name="Light Texel (m)", description="Lightmap texel size in this zone (0 = the game picks)", min=0.0, max=4.0)
    zone_sky_light: _jfloat("skyLight", 1.0, name="Sky Light", description="How much sky light reaches inside", min=0.0, max=4.0)
    zone_sun: _jfloat("sun", 1.0, name="Sun", min=0.0, max=4.0)
    zone_exposure: _jfloat("exposure", 0.0, name="Exposure (EV)", min=-8.0, max=8.0)
    zone_haze: _jfloat("haze", 0.0, name="Haze", min=0.0, max=4.0)
    zone_fog_density: _jfloat("fogDensity", 0.0, name="Fog Density", min=0.0, max=1.0, precision=4)
    zone_fog_falloff: _jfloat("fogFalloff", 0.2, name="Fog Falloff", min=0.0, max=10.0)
    zone_fog_base: _jfloat("fogBase", 0.0, name="Fog Base (m)", min=-1000.0, max=10000.0)
    zone_fog_far: _jfloat("fogFar", 600.0, name="Fog Far (m)", min=1.0, max=100000.0)
    zone_dust: _jfloat("dust", 0.0, name="Dust", min=0.0, max=4.0)
    zone_sky_physical: _jbool("skyPhysical", True, name="Physical Sky")

    # Water Volume settings (scene.json water keys, stored in extra_json)
    water_density: _jfloat("density", 1025.0, name="Density (kg/m³)", min=1.0, max=20000.0)
    water_chop: _jfloat("chop", 1.0, name="Chop", description="Wave height scale", min=0.0, max=10.0)
    water_current: _jvec("current", (0.0, 0.0), name="Current (X, Z m/s)", min=-50.0, max=50.0)
    water_drawn: _jbool("drawn", True, name="Drawn", description="Off: the water pushes and floats things but is not drawn")
    water_tint: _jvec("tint", (0.10, 0.45, 0.42), name="Tint", subtype="COLOR", min=0.0, max=1.0)
    water_clarity: _jfloat("clarity", 18.0, name="Clarity (m)", description="How far you see under water", min=0.1, max=500.0)

    # Light extras (on Blender Light objects)
    light_range: FloatProperty(name="Light Range (m)", default=10.0, min=0.5, max=200.0)
    light_haze: FloatProperty(name="Light Haze", default=1.0, min=0.0, max=5.0)
    light_intensity_override: FloatProperty(
        name="Intensity Override",
        description="Exact LocoLab linear light intensity (>0 overrides Blender watts conversion)",
        default=0.0,
        min=0.0,
        max=500.0,
    )


def _reset_asset_page(self, _context):
    self.asset_page = 0


def _overlay_dirty(self, _context):
    try:
        from . import overlay

        overlay.mark_dirty()
    except Exception:
        pass


def _tip_items():
    from .brush_tips import TIPS

    return [(k, label, desc) for k, label, desc in TIPS]


_brush_previews = None


def brush_previews():
    """The thumbnails of the brush pictures (one collection, freed at unregister)."""
    global _brush_previews
    if _brush_previews is None:
        import bpy.utils.previews

        _brush_previews = bpy.utils.previews.new()
    return _brush_previews


def _brush_root(context):
    from . import assets_browser

    return assets_browser.find_project_root(context.scene) if context and context.scene else None


def _brush_group_items(self, context):
    from .brush_tips import brush_groups

    items = [(g or ".", g or "(loose)", f"Pictures in assets/brushes/{g}") for g in brush_groups(_brush_root(context))]
    _brush_group_items.keep = items or [(".", "(none)", "No PNG in assets/brushes")]
    return _brush_group_items.keep


def _brush_picture_items(self, context):
    from .brush_tips import brush_pictures

    group = getattr(self, "terrain_tip_group", ".") or "."
    pcoll = brush_previews()
    items = []
    for i, (name, path) in enumerate(brush_pictures(_brush_root(context), "" if group == "." else group)):
        icon = pcoll.get(name) or pcoll.load(name, str(path), "IMAGE")
        items.append((name, name.rsplit("/", 1)[-1], str(path), icon.icon_id, i))
    _brush_picture_items.keep = items or [("NONE", "(no PNG in assets/brushes)", "", 0, 0)]
    return _brush_picture_items.keep


def _brush_group_changed(self, context):
    """A new folder: its first picture (the old one's number would point anywhere)."""
    items = _brush_picture_items(self, context)
    if items and items[0][0] != "NONE":
        self.terrain_tip_image = items[0][0]


class LocoSceneProps(bpy.types.PropertyGroup):
    map_name: StringProperty(
        name="Map Name",
        default="blender_map",
    )
    export_dir: StringProperty(
        name="Export Folder",
        subtype="DIR_PATH",
        default="//exported_map",
        description="Output directory for scene.json, meshes/*.wmesh, and textures",
    )
    project_root: StringProperty(
        name="Project Root",
        subtype="DIR_PATH",
        default="",
        description="Path to the LocoLab repo containing assets/ (auto-detected if empty)",
    )
    finished_look: BoolProperty(
        name="Finished Materials",
        default=True,
        description="Use full PBR surface maps on primitive boxes (Level::finished)",
    )
    export_textures: BoolProperty(
        name="Export Textures",
        default=True,
    )
    max_texture_size: IntProperty(
        name="Max Texture Size",
        default=1024,
        min=128,
        max=4096,
    )
    sun_angles: FloatVectorProperty(
        name="Sun Angles (Elev, Azim)",
        description="Where the sun stands: height over the horizon and bearing, in degrees. With the day cycle on, where it stands at noon",
        size=2,
        default=(45.0, -35.0),
    )
    sun_intensity: FloatProperty(
        name="Sun Intensity",
        description="The sun's strength in the game (3.6 is the game's own)",
        default=3.6,
        min=0.0,
        soft_max=10.0,
    )
    physical_sky: BoolProperty(
        name="Physical Sky",
        description="The sky worked out from where the sun is: sky colour, sun disc and the clouds' light move with the sun. "
        "Off: the photographed sky, its sun painted where it was taken",
        default=True,
    )
    day_cycle: BoolProperty(
        name="Day Cycle",
        description="The sun goes round, from sunrise at 6:00 to sunset at 18:00, with the moon and the stars at night",
        default=False,
    )
    day_hour: FloatProperty(
        name="Hour",
        description="The hour the game starts at (0 to 24)",
        default=12.0,
        min=0.0,
        max=24.0,
    )
    day_minutes: FloatProperty(
        name="Minutes per Day",
        description="Real minutes a whole day takes in the game",
        default=24.0,
        min=0.5,
        soft_max=240.0,
    )

    # Unreal-style Asset Browser state
    asset_category: EnumProperty(
        name="Category",
        items=ASSET_CATEGORY_ITEMS,
        default="ALL",
        update=_reset_asset_page,
    )
    asset_search: StringProperty(
        name="Search",
        description="Filter project assets by name or tag",
        default="",
        update=_reset_asset_page,
    )
    asset_index: IntProperty(name="Selected Asset", default=0, min=0)
    asset_view_mode: EnumProperty(
        name="View Mode",
        items=[
            ("GRID", "Grid", "Unreal-style 3D thumbnail grid cards", "IMGDISPLAY", 0),
            ("LIST", "List", "Compact searchable list with thumbnails", "LONGDISPLAY", 1),
        ],
        default="GRID",
    )
    asset_page: IntProperty(name="Page", default=0, min=0)
    asset_snap_floor: BoolProperty(
        name="Snap Bottom to Cursor",
        description="Rest the bottom of newly placed assets on the 3D cursor Z height",
        default=True,
    )
    asset_auto_live_reload: BoolProperty(
        name="Auto-Sync Spawns to Game",
        description="When Live Edit is active, auto-export and hot-reload when placing cars/props/NPCs/boxes/plants",
        default=True,
    )

    # MapLiveEdit settings
    game_exe: StringProperty(
        name="Game Exe",
        subtype="FILE_PATH",
        default=r"C:\dev\_build\gta-loco\RelWithDebInfo\loco_lab.exe",
        description="Path to compiled loco_lab.exe launched by 'Launch Game with Map (Live)'",
    )
    live_host: StringProperty(name="Host", default="127.0.0.1")
    live_port: IntProperty(name="Port", default=7890, min=1024, max=65535)
    live_enabled: BoolProperty(name="Live Edit Active", default=False)
    live_sync_camera: BoolProperty(name="Sync Viewport Camera", default=False)
    live_pull_outgoing: BoolProperty(name="Pull Game Changes", default=True)
    live_status: StringProperty(name="Status", default="Disconnected")

    # Play (Ctrl+P)
    play_spawn: EnumProperty(
        name="Player Starts",
        items=[
            ("CURSOR", "At 3D Cursor", "Player starts on the 3D cursor"),
            ("VIEW", "Under Viewport", "Player starts on the ground under the viewport camera, facing where it looks"),
            ("MAP", "Map's Spawn", "Player starts at the map's Player Spawn"),
        ],
        default="CURSOR",
    )
    play_monitor: IntProperty(name="Monitor", description="Monitor the game window opens on (0 = wherever Windows puts it)", default=2, min=0, max=8)
    play_state: StringProperty(name="Game", default="STOPPED")

    # Placement and painting
    place_grid: FloatProperty(name="Grid Step (m)", description="Snap placed things to this grid (0 = off)", default=0.0, min=0.0, max=50.0)
    place_random_yaw: BoolProperty(name="Random Turn", default=False)
    place_align_normal: BoolProperty(name="Tilt to Surface", default=False)
    place_random_scale: FloatProperty(name="Random Size", description="Vary the size by up to this share", default=0.0, min=0.0, max=0.9, subtype="FACTOR")
    paint_spacing: FloatProperty(name="Spacing (m)", default=2.0, min=0.05, max=100.0)
    paint_radius: FloatProperty(name="Radius (m)", default=1.5, min=0.0, max=100.0)
    paint_count: IntProperty(name="Copies per Dab", default=1, min=1, max=64)

    # Terrain brushes (terrain.py)
    terrain_mode: EnumProperty(name="Brush", items=[
        ("RAISE", "Raise / Lower", "Raise the ground under the brush (Shift: lower it)"),
        ("SMOOTH", "Smooth", "Even out bumps under the brush"),
        ("FLATTEN", "Flatten", "Bring the ground to the height where the stroke began"),
        ("NOISE", "Noise", "Roughen the ground (Shift: the other way)"),
    ], default="RAISE")
    terrain_radius: FloatProperty(name="Radius (m)", default=4.0, min=0.25, max=500.0)
    terrain_strength: FloatProperty(name="Strength", default=0.5, min=0.0, max=1.0, subtype="FACTOR")
    terrain_hardness: FloatProperty(name="Hardness", description="0: a soft dome; 1: full strength to the edge", default=0.0, min=0.0, max=1.0, subtype="FACTOR")
    terrain_tip: EnumProperty(name="Tip", description="What a dab lays inside its circle (paint and sculpt)", items=_tip_items(), default="ROUND")
    terrain_tip_size: FloatProperty(name="Pattern (m)", description="How big the clumps, drops or marks are (the terrain keeps one value every 0.5 m: under 1 m reads as noise)",
                                    default=2.0, min=0.5, max=50.0)
    terrain_tip_density: FloatProperty(name="Cover", description="How much of the circle the pattern covers", default=0.5, min=0.0, max=1.0, subtype="FACTOR")
    terrain_tip_jitter: FloatProperty(name="Jitter", description="Random turn and size of each dab", default=0.5, min=0.0, max=1.0, subtype="FACTOR")
    terrain_tip_seed: IntProperty(name="Pattern", description="Which pattern of clumps, patches or streaks: another number, another pattern", default=1, min=1, max=9999)
    terrain_tip_group: EnumProperty(name="Folder", description="Which folder of assets/brushes the pictures come from", items=_brush_group_items, update=_brush_group_changed)
    terrain_tip_image: EnumProperty(name="Picture", description="A greyscale PNG in assets/brushes: white lays, black does not", items=_brush_picture_items)

    # Debug drawing
    show_collision: BoolProperty(name="Collision", description="Outline what the game collides with", default=False, update=_overlay_dirty)
    show_volumes: BoolProperty(name="Volumes", description="Zones, rooms, water, clouds, occluders", default=True, update=_overlay_dirty)
    show_lights: BoolProperty(name="Light Ranges", default=False, update=_overlay_dirty)
    show_spawns: BoolProperty(name="Spawn Facing", default=True, update=_overlay_dirty)
    show_nav: BoolProperty(name="Navmesh & Cover", description="Walkable cells and cover points from the running game", default=False, update=_overlay_dirty)
    nav_cell: FloatProperty(name="Navmesh Cell (m)", default=1.0, min=0.25, max=4.0)
    viewport_detail: StringProperty(default="FULL")

    # Engine tools
    bake_quality: EnumProperty(
        name="Bake Quality",
        items=[("DRAFT", "Draft", ""), ("NORMAL", "Normal", ""), ("HIGH", "High", ""), ("ULTRA", "Ultra", "")],
        default="NORMAL",
    )
    fly_speed: FloatProperty(name="Fly Speed (m/s)", default=8.0, min=0.5, max=400.0)

    def show_overlay_any(self) -> bool:
        return self.show_collision or self.show_volumes or self.show_lights or self.show_spawns or self.show_nav


CLASSES = (LocoAssetItem, LocoTerrainLayer, LocoFoliageKind, LocoObjectProps, LocoSceneProps)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.Object.loco = PointerProperty(type=LocoObjectProps)
    bpy.types.Scene.loco = PointerProperty(type=LocoSceneProps)
    bpy.types.Scene.loco_assets = CollectionProperty(type=LocoAssetItem)


def unregister():
    global _brush_previews
    if _brush_previews is not None:
        import bpy.utils.previews

        bpy.utils.previews.remove(_brush_previews)
        _brush_previews = None
    del bpy.types.Scene.loco_assets
    del bpy.types.Scene.loco
    del bpy.types.Object.loco
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)

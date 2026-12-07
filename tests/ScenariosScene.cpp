// ScenariosScene.cpp - Headless E2E checks for data-driven Blender scenes (SceneFormat):
// JSON round-trip, TriangleMesh (btBvhTriangleMeshShape) and Compound (btCompoundShape) physics,
// live transform/scale updates, HD..SLOD4 LOD selection, and MILO interior room/portal visibility.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

#include "TestKit.h"
#include "app/DevServer.h"
#include "app/MapLiveEdit.h"
#include "world/SceneFormat.h"

namespace fs = std::filesystem;

namespace {

using namespace kit;

// Appends a quad (two CCW triangles) to an 8-float-per-vertex wmesh buffer.
void AddQuad(std::vector<float>& v, std::vector<uint32_t>& idx, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d) {
    const glm::vec3 n    = SafeNormalize(glm::cross(b - a, c - a), kUp);
    const uint32_t  base = static_cast<uint32_t>(v.size() / 8);
    auto            push = [&](const glm::vec3& p, float u, float tv) {
        v.insert(v.end(), {p.x, p.y, p.z, n.x, n.y, n.z, u, tv});
    };
    push(a, 0.0f, 0.0f);
    push(b, 1.0f, 0.0f);
    push(c, 1.0f, 1.0f);
    push(d, 0.0f, 1.0f);
    idx.insert(idx.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}

// Builds a solid triangle-mesh ground deck + smooth ramp (z = 0..4 flat at y=0, z = 4..10 rising to y=1.2, z = 10..16 flat at y=1.2).
void BuildRampMesh(std::vector<float>& v, std::vector<uint32_t>& idx) {
    const float w = 4.0f;
    // Flat approach deck
    AddQuad(v, idx, {-w, 0.0f, -4.0f}, {w, 0.0f, -4.0f}, {w, 0.0f, 4.0f}, {-w, 0.0f, 4.0f});
    // Gentle slope (1.2 m rise over 6 m -> ~11.3 deg, easily walkable)
    AddQuad(v, idx, {-w, 0.0f, 4.0f}, {w, 0.0f, 4.0f}, {w, 1.2f, 10.0f}, {-w, 1.2f, 10.0f});
    // Upper terrace
    AddQuad(v, idx, {-w, 1.2f, 10.0f}, {w, 1.2f, 10.0f}, {w, 1.2f, 28.0f}, {-w, 1.2f, 28.0f});
}

void SceneRoundTrip(Simulation&, Report& r) {
    Level src;
    src.finished    = true;
    src.playerSpawn = {1.5f, 0.0f, 2.5f};
    src.playerYaw   = 0.75f;
    src.sunAngles   = {42.0f, -35.0f};
    src.markers.push_back({"lobby", {4.0f, 0.0f, 5.0f}, 1.57f});
    src.lights.push_back({{0.0f, 3.0f, 0.0f}, {1.0f, 0.9f, 0.8f}, 8.0f, 12.0f});

    auto sc          = std::make_shared<LevelScene>();
    sc->name         = "roundtrip_demo";
    sc->sourceBlend  = "maps/roundtrip.blend";
    sc->lightGuids.push_back("guid-light-001");

    SceneArchetype arch;
    arch.id        = "building_office_a";
    arch.source    = "libs/buildings.blend";
    arch.surface   = Surface::Brick;
    arch.climbable = false;
    arch.boundsMin = {-5.0f, 0.0f, -5.0f};
    arch.boundsMax = {5.0f, 12.0f, 5.0f};
    arch.lods.push_back({LodLevel::HD, "meshes/office_hd.wmesh", "", 40.0f});
    arch.lods.push_back({LodLevel::LOD, "meshes/office_lod.wmesh", "", 120.0f});
    arch.lods.push_back({LodLevel::SLOD1, "meshes/office_slod1.wmesh", "", 320.0f});
    arch.lods.push_back({LodLevel::SLOD2, "meshes/office_slod2.wmesh", "", 850.0f});
    arch.collider.kind = SceneCollider::Kind::Compound;
    ShapeDesc::CompoundChild part;
    part.kind      = ShapeDesc::CompoundChild::Box;
    part.local.pos = {0.0f, 6.0f, 0.0f};
    part.half      = {5.0f, 6.0f, 5.0f};
    arch.collider.parts.push_back(part);
    sc->archetypes.push_back(arch);

    SceneInstance inst;
    inst.guid      = "11111111-2222-3333-4444-555555555555";
    inst.name      = "Office_Main";
    inst.archetype = "building_office_a";
    inst.pos       = {10.0f, 0.0f, -8.0f};
    inst.rot       = YawQuat(0.5f);
    inst.scale     = {1.2f, 1.0f, 1.2f};
    inst.lodBias   = 1.25f;
    inst.room      = "";
    sc->instances.push_back(inst);

    SceneInterior interior;
    interior.guid = "int-001";
    interior.name = "Apartment_01";
    interior.min  = {-6.0f, 0.0f, -6.0f};
    interior.max  = {6.0f, 4.0f, 6.0f};
    interior.rooms.push_back({"room-hall", "Hall", "Apartment_01", {-6.0f, 0.0f, -6.0f}, {0.0f, 4.0f, 6.0f}, "int_warm", -1});
    interior.rooms.push_back({"room-living", "Living", "Apartment_01", {0.0f, 0.0f, -6.0f}, {6.0f, 4.0f, 6.0f}, "int_day", -1});
    ScenePortal portal;
    portal.guid         = "portal-001";
    portal.name         = "HallToLiving";
    portal.roomA        = "room-hall";
    portal.roomB        = "room-living";
    portal.corners[0]   = {0.0f, 0.0f, -1.0f};
    portal.corners[1]   = {0.0f, 0.0f, 1.0f};
    portal.corners[2]   = {0.0f, 2.4f, 1.0f};
    portal.corners[3]   = {0.0f, 2.4f, -1.0f};
    portal.fadeDistance = 40.0f;
    interior.portals.push_back(portal);
    sc->interiors.push_back(interior);

    SceneOccluder occ;
    occ.guid   = "occ-001";
    occ.name   = "WallOccluder";
    occ.center = {10.0f, 4.0f, -8.0f};
    occ.half   = {4.5f, 4.0f, 0.4f};
    sc->occluders.push_back(occ);

    src.scene = sc;

    const Json dumped = SaveSceneToJson(src);
    Level      loaded;
    std::string err;
    r.True("scene json reload ok", LoadSceneFromJson(dumped, "", loaded, &err));
    r.True("loaded has scene", loaded.scene != nullptr);
    if (!loaded.scene) return;
    r.True("archetype count preserved", loaded.scene->archetypes.size() == 1);
    r.True("xref source preserved", loaded.scene->archetypes[0].source == "libs/buildings.blend");
    r.True("lod chain preserved", loaded.scene->archetypes[0].lods.size() == 4 && loaded.scene->archetypes[0].lods[2].level == LodLevel::SLOD1);
    r.True("collider kind preserved", loaded.scene->archetypes[0].collider.kind == SceneCollider::Kind::Compound);
    r.True("instance guid preserved", loaded.scene->FindInstance("11111111-2222-3333-4444-555555555555") != nullptr);
    r.Near("instance scale x", loaded.scene->instances[0].scale.x, 1.2f, 1e-4f, "");
    r.True("interior rooms preserved", loaded.scene->interiors.size() == 1 && loaded.scene->interiors[0].rooms.size() == 2);
    r.True("interior portal preserved", loaded.scene->interiors[0].portals.size() == 1);
    r.True("occluder preserved", loaded.scene->occluders.size() == 1);
    r.True("light guid preserved", loaded.scene->FindLightIndex("guid-light-001") == 0);
}

void ScenePhysicsMesh(Simulation& sim, Report& r) {
    const fs::path tmpDir    = fs::temp_directory_path() / "loco_scene_test_mesh";
    const fs::path wmeshPath = tmpDir / "meshes" / "ramp_hd.wmesh";
    const fs::path scenePath = tmpDir / "scene.json";

    std::vector<float>    verts;
    std::vector<uint32_t> idxs;
    BuildRampMesh(verts, idxs);

    std::string err;
    r.True("write wmesh ok", WriteWmeshFile(wmeshPath.string(), verts, idxs, {0.6f, 0.6f, 0.65f, 1.0f}, 0.0f, 0.7f, &err));

    Level src;
    src.finished    = true;
    src.playerSpawn = {0.0f, 0.05f, 0.0f};
    src.playerYaw   = 0.0f;

    auto sc   = std::make_shared<LevelScene>();
    sc->name  = "mesh_ramp_test";
    SceneArchetype arch;
    arch.id            = "ramp_deck";
    arch.collider.kind = SceneCollider::Kind::Mesh;
    arch.collider.mesh = "@hd";
    arch.lods.push_back({LodLevel::HD, "meshes/ramp_hd.wmesh", "", 80.0f});
    sc->archetypes.push_back(arch);

    SceneInstance inst;
    inst.guid      = "guid-ramp-001";
    inst.name      = "RampDeck";
    inst.archetype = "ramp_deck";
    inst.pos       = {0.0f, 0.0f, 0.0f};
    sc->instances.push_back(inst);

    // Also add a Compound L-shaped pillar on the upper deck at x=2.5, z=13.
    SceneArchetype pillar;
    pillar.id            = "compound_pillar";
    pillar.collider.kind = SceneCollider::Kind::Compound;
    ShapeDesc::CompoundChild base;
    base.kind      = ShapeDesc::CompoundChild::Box;
    base.local.pos = {0.0f, 0.5f, 0.0f};
    base.half      = {0.6f, 0.5f, 0.6f};
    ShapeDesc::CompoundChild top;
    top.kind      = ShapeDesc::CompoundChild::Box;
    top.local.pos = {0.0f, 1.5f, 0.0f};
    top.half      = {0.3f, 0.5f, 0.3f};
    pillar.collider.parts.push_back(base);
    pillar.collider.parts.push_back(top);
    sc->archetypes.push_back(pillar);

    SceneInstance pillarInst;
    pillarInst.guid      = "guid-pillar-001";
    pillarInst.name      = "CompoundPillar";
    pillarInst.archetype = "compound_pillar";
    pillarInst.pos       = {2.5f, 1.2f, 13.0f};
    sc->instances.push_back(pillarInst);

    src.scene = sc;
    r.True("write scene.json ok", SaveSceneToFile(scenePath.string(), src, &err));

    SimOptions opt   = sim.Options();
    opt.level        = "scene:" + scenePath.string();
    opt.spawnNpcs    = false;
    opt.spawnCars    = false;
    opt.spawnProps   = false;
    r.True("sim init on scene.json ok", sim.Init(opt, &err));
    if (!sim.GetLevel().scene) return;

    // 1. Raycast against the TriangleMesh ramp & upper deck (zero LevelBox in this level!).
    r.True("level has zero boxes", sim.GetLevel().boxes.empty());
    RayHit hitDeck;
    sim.Physics().Raycast({0.0f, 3.0f, 14.0f}, {0.0f, -2.0f, 14.0f}, hitDeck, Layer::Static);
    r.True("ray hits triangle mesh upper deck", hitDeck.hit);
    r.Near("upper deck y", hitDeck.point.y, 1.2f, 0.03f, "m");
    r.Min("upper deck normal y", hitDeck.normal.y, 0.98f, "");

    RayHit hitRamp;
    sim.Physics().Raycast({0.0f, 3.0f, 7.0f}, {0.0f, -2.0f, 7.0f}, hitRamp, Layer::Static);
    r.True("ray hits triangle mesh slope", hitRamp.hit);
    r.Near("slope midpoint y", hitRamp.point.y, 0.6f, 0.04f, "m");

    // 2. Raycast against the Compound pillar, then live-move and live-scale it via UpdateSceneInstanceTransform!
    RayHit hitPillar;
    sim.Physics().Raycast({2.5f, 4.0f, 13.0f}, {2.5f, 1.2f, 13.0f}, hitPillar, Layer::Static);
    r.True("ray hits compound pillar", hitPillar.hit);
    r.Near("compound pillar top y", hitPillar.point.y, 3.2f, 0.04f, "m");

    r.True("live move & scale compound ok", sim.UpdateSceneInstanceTransform("guid-pillar-001", {-2.5f, 1.2f, 13.0f}, kQuatIdentity, {1.0f, 2.0f, 1.0f}));
    RayHit missOld;
    sim.Physics().Raycast({2.5f, 4.0f, 13.0f}, {2.5f, 1.5f, 13.0f}, missOld, Layer::Static);
    r.True("old pillar spot now empty", !missOld.hit);
    RayHit hitMoved;
    sim.Physics().Raycast({-2.5f, 6.0f, 13.0f}, {-2.5f, 1.2f, 13.0f}, hitMoved, Layer::Static);
    r.True("moved & scaled compound hit", hitMoved.hit);
    r.Near("scaled compound top y", hitMoved.point.y, 5.2f, 0.06f, "m");

    // 3. Walk the real Character up the pure TriangleMesh ramp onto the 1.2 m upper deck!
    kit::Run(sim, 0.4f, nullptr);
    kit::Run(sim, 4.0f, [](float) {
        PlayerControls c;
        c.move = {0.0f, 1.0f};
        return c;
    });
    kit::Run(sim, 0.4f, nullptr);
    r.Near("character standing on upper deck y", sim.Player().Position().y, 1.2f, 0.08f, "m");
    r.Min("character advanced onto upper deck", sim.Player().Position().z, 10.5f, "m");

    std::error_code ec;
    fs::remove_all(tmpDir, ec);
}

void SceneLodAndInteriors(Simulation&, Report& r) {
    LevelScene sc;
    SceneArchetype arch;
    arch.id = "tower";
    arch.lods.push_back({LodLevel::HD, "hd.wmesh", "", 30.0f});
    arch.lods.push_back({LodLevel::LOD, "lod.wmesh", "", 100.0f});
    arch.lods.push_back({LodLevel::SLOD1, "slod1.wmesh", "", 300.0f});
    arch.lods.push_back({LodLevel::SLOD2, "slod2.wmesh", "", 700.0f});
    sc.archetypes.push_back(arch);

    SceneInstance inst;
    inst.guid      = "tower-1";
    inst.archetype = "tower";
    sc.instances.push_back(inst);

    r.True("lod HD at 15m", sc.SelectLod(inst, 15.0f) == 0);
    r.True("lod LOD at 60m", sc.SelectLod(inst, 60.0f) == 1);
    r.True("lod SLOD1 at 200m", sc.SelectLod(inst, 200.0f) == 2);
    r.True("lod SLOD2 at 500m", sc.SelectLod(inst, 500.0f) == 3);
    r.True("culled past 700m", sc.SelectLod(inst, 750.0f) == -1);

    inst.lodBias = 2.0f;
    r.True("lodBias 2x keeps HD at 50m", sc.SelectLod(inst, 50.0f) == 0);
    inst.lodDistOverride = 80.0f;
    r.True("lodDistOverride culls at 90m", sc.SelectLod(inst, 90.0f) == -1);

    // MILO interior: Exterior <-> Hall <-> Vault (portal between Hall & Vault disabled when door shut).
    SceneInterior bank;
    bank.guid = "int-bank";
    bank.name = "Bank";
    bank.min  = {-10.0f, 0.0f, 0.0f};
    bank.max  = {10.0f, 5.0f, 20.0f};
    bank.rooms.push_back({"r-hall", "Hall", "Bank", {-10.0f, 0.0f, 0.0f}, {10.0f, 5.0f, 10.0f}, "", -1});
    bank.rooms.push_back({"r-vault", "Vault", "Bank", {-10.0f, 0.0f, 10.0f}, {10.0f, 5.0f, 20.0f}, "", -1});

    ScenePortal frontDoor;
    frontDoor.guid         = "p-front";
    frontDoor.roomA        = "";
    frontDoor.roomB        = "r-hall";
    frontDoor.corners[0]   = {-1.5f, 0.0f, 0.0f};
    frontDoor.corners[1]   = {1.5f, 0.0f, 0.0f};
    frontDoor.corners[2]   = {1.5f, 3.0f, 0.0f};
    frontDoor.corners[3]   = {-1.5f, 3.0f, 0.0f};
    frontDoor.fadeDistance = 30.0f;

    ScenePortal vaultDoor;
    vaultDoor.guid         = "p-vault";
    vaultDoor.roomA        = "r-hall";
    vaultDoor.roomB        = "r-vault";
    vaultDoor.corners[0]   = {-1.0f, 0.0f, 10.0f};
    vaultDoor.corners[1]   = {1.0f, 0.0f, 10.0f};
    vaultDoor.corners[2]   = {1.0f, 2.5f, 10.0f};
    vaultDoor.corners[3]   = {-1.0f, 2.5f, 10.0f};
    vaultDoor.fadeDistance = 25.0f;
    vaultDoor.enabled      = true;

    bank.portals.push_back(frontDoor);
    bank.portals.push_back(vaultDoor);
    sc.interiors.push_back(bank);

    r.True("outside is limbo/null room", sc.RoomAt({0.0f, 1.5f, -5.0f}) == nullptr);
    r.True("inside hall detected", sc.RoomAt({0.0f, 1.5f, 5.0f}) != nullptr && sc.RoomAt({0.0f, 1.5f, 5.0f})->guid == "r-hall");

    // Looking into bank from z=-5 (+Z): sees exterior, hall and vault through aligned open portals.
    auto visOpen = sc.VisibleRooms({0.0f, 1.5f, -5.0f}, {0.0f, 0.0f, 1.0f});
    r.True("sees exterior + hall + vault", visOpen.count("") && visOpen.count("r-hall") && visOpen.count("r-vault"));

    // Looking away from bank (-Z): only sees exterior.
    auto visAway = sc.VisibleRooms({0.0f, 1.5f, -5.0f}, {0.0f, 0.0f, -1.0f});
    r.True("looking away culls interior", visAway.count("") && !visAway.count("r-hall") && !visAway.count("r-vault"));

    // Close vault portal: hall visible, vault culled.
    sc.interiors[0].portals[1].enabled = false;
    auto visClosed = sc.VisibleRooms({0.0f, 1.5f, -5.0f}, {0.0f, 0.0f, 1.0f});
    r.True("closed portal culls vault", visClosed.count("r-hall") && !visClosed.count("r-vault"));
}

void SceneBlenderDemo(Simulation& sim, Report& r) {
    SimOptions  opt  = sim.Options();
    opt.level        = "scene:maps/blender_demo/scene.json";
    opt.spawnNpcs    = false;
    opt.spawnProps   = false;
    std::string err;
    r.True("blender demo scene loads ok", sim.Init(opt, &err));
    const Level& lvl = sim.GetLevel();
    r.True("blender demo has LevelScene", lvl.scene != nullptr);
    if (!lvl.scene) return;
    const LevelScene& sc = *lvl.scene;

    r.True("blender demo has >= 11 archetypes", sc.archetypes.size() >= 11);
    r.True("blender demo has >= 12 instances", sc.instances.size() >= 12);
    const SceneArchetype* tower = sc.FindArchetype("modular_tower");
    r.True("modular_tower has 3 LODs (HD/LOD/SLOD1)", tower && tower->lods.size() == 3);
    r.True("blender demo has MILO house (>=2 rooms, >=3 portals)",
           sc.interiors.size() >= 1 && sc.interiors[0].rooms.size() >= 2 && sc.interiors[0].portals.size() >= 3);
    r.True("blender demo has occluder, 3 lights, 2 glass panels, car, markers",
           sc.occluders.size() == 1 && lvl.lights.size() == 3 && lvl.panels.size() == 2 && lvl.cars.size() == 1 &&
               lvl.FindMarker("terrace") != nullptr && lvl.FindMarker("house") != nullptr && lvl.FindMarker("bedroom") != nullptr);

    // Physics verification on real Blender-exported .wmesh and compound colliders
    RayHit hitTerrace;
    sim.Physics().Raycast({0.0f, 4.0f, 14.0f}, {0.0f, -2.0f, 14.0f}, hitTerrace, Layer::Static);
    r.True("ray hits Blender-exported terrace", hitTerrace.hit);
    r.Near("Blender terrace height", hitTerrace.point.y, 1.2f, 0.04f, "m");

    RayHit hitTowerA, hitTowerB;
    sim.Physics().Raycast({10.0f, 10.0f, 6.0f}, {10.0f, 0.0f, 6.0f}, hitTowerA, Layer::Static);
    sim.Physics().Raycast({-10.0f, 10.0f, 6.0f}, {-10.0f, 0.0f, 6.0f}, hitTowerB, Layer::Static);
    r.True("both XRef tower instances collide", hitTowerA.hit && hitTowerB.hit);
    r.Near("Tower A roof height", hitTowerA.point.y, 8.0f, 0.05f, "m");

    // House roof & interior furniture physics
    RayHit hitRoof;
    sim.Physics().Raycast({-8.0f, 6.0f, -10.0f}, {-8.0f, 0.0f, -10.0f}, hitRoof, Layer::Static);
    r.True("ray hits DemoHouse roof", hitRoof.hit);
    r.Near("DemoHouse roof top y", hitRoof.point.y, 3.48f, 0.05f, "m");

    // Front doorway is open (walkable from exterior into LivingRoom!)
    RayHit doorClear;
    sim.Physics().Raycast({-9.9f, 1.2f, -2.5f}, {-9.9f, 1.2f, -5.5f}, doorClear, Layer::Static);
    r.True("DemoHouse front doorway is open", !doorClear.hit);

    // Bed inside Bedroom (floor 0.04 + bed top 0.55 = 0.59 m)
    RayHit hitBed;
    sim.Physics().Raycast({-6.5f, 2.0f, -14.3f}, {-6.5f, 0.1f, -14.3f}, hitBed, Layer::Static);
    r.True("ray hits Bedroom bed", hitBed.hit);
    r.Near("Bedroom bed height", hitBed.point.y, 0.59f, 0.06f, "m");

    // MILO interior portal culling on DemoHouse:
    // 1. Standing outside front door looking in (-Z) -> sees exterior + LivingRoom + Bedroom
    auto visFront = sc.VisibleRooms({-9.9f, 1.5f, -1.5f}, {0.0f, 0.0f, -1.0f});
    r.True("looking through front door sees LivingRoom & Bedroom", visFront.size() == 3);
    // 2. Looking away from house (+Z) -> culls both rooms
    auto visAway = sc.VisibleRooms({-9.9f, 1.5f, -1.5f}, {0.0f, 0.0f, 1.0f});
    r.True("looking away from house culls both rooms", visAway.size() == 1);
    // 3. Standing BEHIND solid back wall (z = -20) looking toward house (+Z) -> half-space check culls BOTH rooms!
    auto visBehind = sc.VisibleRooms({-8.0f, 1.5f, -20.0f}, {0.0f, 0.0f, 1.0f});
    r.True("standing behind back wall culls entire house interior", visBehind.size() == 1);
    // 4. Inside LivingRoom & Bedroom detection
    const SceneRoom* rmLiv = sc.RoomAt({-8.0f, 1.5f, -7.0f});
    const SceneRoom* rmBed = sc.RoomAt({-8.0f, 1.5f, -13.0f});
    r.True("RoomAt detects LivingRoom & Bedroom", rmLiv && rmLiv->name == "LivingRoom" && rmBed && rmBed->name == "Bedroom");

    // Walk the real Character up the Blender-exported ramp to the upper terrace
    kit::Run(sim, 0.3f, nullptr);
    kit::Run(sim, 3.6f, [](float) {
        PlayerControls c;
        c.move = {0.0f, 1.0f};
        return c;
    });
    kit::Run(sim, 0.3f, nullptr);
    r.Near("character walked up Blender ramp to terrace", sim.Player().Position().y, 1.2f, 0.08f, "m");
}

void SceneLiveEditHttp(Simulation& sim, Report& r) {
    SimOptions  opt = sim.Options();
    opt.level       = "scene:maps/blender_demo/scene.json";
    opt.spawnNpcs   = false;
    opt.spawnProps  = false;
    opt.spawnCars   = false;
    std::string err;
    r.True("live edit sim init ok", sim.Init(opt, &err));
    if (!sim.GetLevel().scene) return;

    // Locate ModularTower_A's persistent GUID from the real Blender export.
    std::string towerGuid;
    for (const SceneInstance& inst : sim.GetLevel().scene->instances) {
        if (inst.name == "ModularTower_A") towerGuid = inst.guid;
    }
    r.True("found ModularTower_A guid", !towerGuid.empty());

    DevServer   server;
    MapLiveEdit live(sim);
    live.Mount(server);
    r.True("dev server started on ephemeral port", server.Start(0, "127.0.0.1", &err));
    const uint16_t port = server.Port();
    r.True("bound port > 0", port > 0);

    // Helper: runs a real HTTP request on a worker thread while the main thread drains DevServer.
    auto call = [&](const std::string& method, const std::string& path, const std::string& body, int& status, std::string& resp) -> bool {
        std::atomic<bool> done{false};
        bool              ok = false;
        std::thread       t([&] {
            ok = HttpClientRequest("127.0.0.1", port, method, path, body, status, resp);
            done.store(true, std::memory_order_release);
        });
        while (!done.load(std::memory_order_acquire)) {
            server.DrainMainThread();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        t.join();
        return ok;
    };

    // 1. GET /health
    int         status = 0;
    std::string resp;
    r.True("GET /health ok", call("GET", "/health", "", status, resp) && status == 200);
    Json j;
    const int initInstCount = static_cast<int>(sim.GetLevel().scene->instances.size());
    r.True("health json valid", Json::Parse(resp, j) && j["ok"].Bool() && j["level"].Str() == "blender_demo" && j["instances"].Int() == initInstCount);

    // 2. POST /scene/update: move ModularTower_A from [10, 0, 6] to [14, 0, 6] and scale Y by 1.5 (8 m -> 12 m)
    const std::string upd = "{\"updates\":[{\"kind\":\"instance\",\"guid\":\"" + towerGuid +
                            "\",\"pos\":[14,0,6],\"rot\":[0,0,0,1],\"scale\":[1,1.5,1],\"lodBias\":1.75}]}";
    r.True("POST /scene/update ok", call("POST", "/scene/update", upd, status, resp) && status == 200);
    r.True("update applied == 1", Json::Parse(resp, j) && j["applied"].Int() == 1);

    RayHit missOld, hitMoved;
    sim.Physics().Raycast({10.0f, 10.0f, 6.0f}, {10.0f, 0.5f, 6.0f}, missOld, Layer::Static);
    sim.Physics().Raycast({14.0f, 15.0f, 6.0f}, {14.0f, 0.5f, 6.0f}, hitMoved, Layer::Static);
    r.True("old tower spot empty after live HTTP move", !missOld.hit);
    r.True("new tower spot hit after live HTTP move", hitMoved.hit);
    r.Near("live scaled tower roof y", hitMoved.point.y, 12.0f, 0.08f, "m");
    const SceneInstance* updatedInst = sim.GetLevel().scene->FindInstance(towerGuid);
    r.Near("live lodBias updated", updatedInst ? updatedInst->lodBias : 0.0f, 1.75f, 1e-3f, "");

    // 3. POST /scene/spawn: spawn a new tower at an open spot [22, 0, -22]
    const std::string spawnBody =
        "{\"guid\":\"guid-live-tower\",\"name\":\"LiveTower\",\"archetype\":\"modular_tower\",\"pos\":[22,0,-22],\"rot\":[0,0,0,1],\"scale\":[1,1,1]}";
    r.True("POST /scene/spawn 201", call("POST", "/scene/spawn", spawnBody, status, resp) && status == 201);
    RayHit hitSpawn;
    sim.Physics().Raycast({22.0f, 10.0f, -22.0f}, {22.0f, 0.5f, -22.0f}, hitSpawn, Layer::Static);
    r.True("live spawned tower collides", hitSpawn.hit);
    r.Near("live spawned tower roof y", hitSpawn.point.y, 8.0f, 0.06f, "m");

    // 4. DELETE /scene/entity/guid-live-tower
    r.True("DELETE /scene/entity ok", call("DELETE", "/scene/entity/guid-live-tower", "", status, resp) && status == 200);
    RayHit missDeleted;
    sim.Physics().Raycast({22.0f, 10.0f, -22.0f}, {22.0f, 0.5f, -22.0f}, missDeleted, Layer::Static);
    r.True("deleted tower collider removed", !missDeleted.hit);

    // 5. POST /scene/archetype (live brand-new mesh created in Blender via Shift+A) + spawn + portal toggle
    const fs::path liveWmesh = fs::path(sim.GetLevel().scene->baseDir) / "meshes" / "live_test_box_hd.wmesh";
    std::vector<float>    boxV;
    std::vector<uint32_t> boxI;
    AddQuad(boxV, boxI, {-1.0f, 1.0f, -1.0f}, {1.0f, 1.0f, -1.0f}, {1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, 1.0f});
    r.True("write live archetype wmesh ok", WriteWmeshFile(liveWmesh.string(), boxV, boxI));
    const std::string archBody =
        "{\"id\":\"live_test_box\",\"boundsMin\":[-1,0,-1],\"boundsMax\":[1,1,1],"
        "\"lods\":[{\"level\":\"HD\",\"mesh\":\"meshes/live_test_box_hd.wmesh\",\"distance\":60}],"
        "\"collider\":{\"kind\":\"mesh\",\"mesh\":\"@hd\"}}";
    r.True("POST /scene/archetype ok", call("POST", "/scene/archetype", archBody, status, resp) && status == 200);
    const std::string spawnNewArch =
        "{\"guid\":\"guid-live-box\",\"name\":\"LiveBox\",\"archetype\":\"live_test_box\",\"pos\":[3,0,2],\"rot\":[0,0,0,1],\"scale\":[1,1,1]}";
    r.True("spawn live new archetype 201", call("POST", "/scene/spawn", spawnNewArch, status, resp) && status == 201);
    RayHit hitLiveBox;
    sim.Physics().Raycast({3.0f, 4.0f, 2.0f}, {3.0f, -1.0f, 2.0f}, hitLiveBox, Layer::Static);
    r.True("live new archetype collides", hitLiveBox.hit);
    r.Near("live new archetype height", hitLiveBox.point.y, 1.0f, 0.04f, "m");
    call("DELETE", "/scene/entity/guid-live-box", "", status, resp);
    std::error_code ecClean;
    fs::remove(liveWmesh, ecClean);
    fs::path liveMeta = liveWmesh;
    liveMeta.replace_extension(".json");
    fs::remove(liveMeta, ecClean);

    // 6. Bidirectional OutgoingChanges (game -> Blender)
    OutgoingChange ch;
    ch.guid   = towerGuid;
    ch.hasPos = true;
    ch.pos    = {15.0f, 0.0f, 6.0f};
    live.PushOutgoing(ch);
    r.True("GET /scene/outgoing ok", call("GET", "/scene/outgoing", "", status, resp) && status == 200);
    r.True("outgoing delivered 1 change", Json::Parse(resp, j) && j["changes"].Items().size() == 1 && j["changes"].Items()[0]["guid"].Str() == towerGuid);
    r.True("second GET /scene/outgoing empty", call("GET", "/scene/outgoing", "", status, resp) && Json::Parse(resp, j) && j["changes"].Items().empty());

    server.Stop();
}

void SceneTestLevelBlend(Simulation& sim, Report& r) {
    // 1. Direct JSON parity check against C++ BuildAnimationTestLevel() before SurveyClimbEdges adds mark bands.
    const Level ref = BuildAnimationTestLevel();
    Level       loaded;
    std::string err;
    r.True("test_level scene.json loads ok", LoadSceneFromFile("scene:maps/test_level/scene.json", loaded, &err));
    r.True("test_level has LevelScene", loaded.scene != nullptr);
    // test_level.blend is the user's working map: Blender may add things (NPCs, clouds, plants), so the
    // export must hold at least what the C++ level has, never less.
    r.True("test_level boxes parity", loaded.boxes.size() == ref.boxes.size());
    r.True("test_level lights kept", loaded.lights.size() >= ref.lights.size());
    r.True("test_level zones kept", loaded.zones.size() >= ref.zones.size());
    r.True("test_level teleport portals kept", loaded.portals.size() >= ref.portals.size());
    r.True("test_level fixtures kept", loaded.fixtures.size() >= ref.fixtures.size());
    r.True("test_level decals kept", loaded.decals.size() >= ref.decals.size());
    r.True("test_level props kept", loaded.props.size() >= ref.props.size());
    r.True("test_level npcs kept", loaded.npcs.size() >= ref.npcs.size());
    r.True("test_level cars kept", loaded.cars.size() >= ref.cars.size());
    r.True("test_level clouds kept", loaded.clouds.size() >= ref.clouds.size());
    r.True("test_level markers kept", loaded.markers.size() >= ref.markers.size());
    r.True("test_level labels kept", loaded.labels.size() >= ref.labels.size());
    r.True("apartment zone preserved", loaded.ZoneAt({kApartmentX + 2.0f, kApartmentFloor + 1.0f, 2.0f}) != nullptr);
    r.True("apartment zone reflections & openings preserved",
           !loaded.zones.empty() && !loaded.zones[0].reflections.empty() && !loaded.zones[0].openings.empty());

    // 2. Boot full Simulation on the Blender-exported test_level (with props, cars, NPCs, fixtures)
    SimOptions opt = sim.Options();
    opt.level      = "scene:maps/test_level/scene.json";
    opt.spawnNpcs  = true;
    opt.spawnProps = true;
    opt.spawnCars  = true;
    r.True("test_level sim init ok", sim.Init(opt, &err));
    r.True("test_level spawned every car", sim.Cars().size() == loaded.cars.size());
    r.True("test_level spawned every prop", sim.Props().size() == loaded.props.size());
    size_t carDrivers = 0;
    for (const CarSpawn& c : loaded.cars) {
        if (c.driver) ++carDrivers;
    }
    r.True("test_level spawned player + npcs + car drivers", sim.Characters().size() == 1 + loaded.npcs.size() + carDrivers);

    // 3. Physics verification across Gym, Bridge, Proving Ground, and 10th-floor Apartment
    RayHit hitGym, hitBridge, hitApt;
    sim.Physics().Raycast({0.0f, 3.0f, 0.0f}, {0.0f, -2.0f, 0.0f}, hitGym, Layer::Static);
    sim.Physics().Raycast({48.0f, 3.0f, 0.0f}, {48.0f, -2.0f, 0.0f}, hitBridge, Layer::Static);
    sim.Physics().Raycast({kApartmentX + 1.15f, kApartmentFloor + 2.0f, 3.0f}, {kApartmentX + 1.15f, kApartmentFloor - 2.0f, 3.0f}, hitApt, Layer::Static);
    r.True("test_level gym floor collides", hitGym.hit);
    // The ground is the first box; its top comes from the file (the user may have reshaped it).
    const float groundTop = loaded.boxes.empty() ? 0.0f : loaded.boxes[0].center.y + loaded.boxes[0].half.y;
    r.Near("test_level gym floor y", hitGym.point.y, groundTop, 0.03f, "m");
    r.True("test_level bridge collides", hitBridge.hit);
    r.True("test_level 10th-floor apartment floor collides", hitApt.hit);
    r.Near("test_level apartment floor y", hitApt.point.y, kApartmentFloor, 0.05f, "m");

    // 4. Live HTTP edit & delete of a primitive LevelBox from test_level.blend (the 1m blue obstacle at [1.5, 0.5, -10])
    const LevelScene* sc = sim.GetLevel().scene.get();
    std::string       obsGuid;
    for (size_t i = 0; i < sim.GetLevel().boxes.size() && sc && i < sc->boxGuids.size(); ++i) {
        const LevelBox& b = sim.GetLevel().boxes[i];
        if (glm::distance(b.center, glm::vec3(1.5f, 0.5f, -10.0f)) < 0.05f) {
            obsGuid = sc->boxGuids[i];
            break;
        }
    }
    r.True("found obstacle box guid in test_level", !obsGuid.empty());
    if (!obsGuid.empty()) {
        DevServer   server;
        int         boxRebuilds = 0;
        LiveEditRenderHooks hooks;
        hooks.rebuildBoxes = [&]() { ++boxRebuilds; };
        MapLiveEdit live(sim, std::move(hooks));
        live.Mount(server);
        r.True("test_level dev server started", server.Start(0, "127.0.0.1", &err));
        const uint16_t port = server.Port();
        auto           call = [&](const std::string& method, const std::string& path, const std::string& body, int& status, std::string& resp) {
            std::atomic<bool> done{false};
            bool              ok = false;
            std::thread       t([&] {
                ok = HttpClientRequest("127.0.0.1", port, method, path, body, status, resp);
                done.store(true, std::memory_order_release);
            });
            while (!done.load(std::memory_order_acquire)) {
                server.DrainMainThread();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            t.join();
            return ok;
        };
        int         status = 0;
        std::string resp;
        const std::string upd = "{\"updates\":[{\"kind\":\"box\",\"guid\":\"" + obsGuid +
                                "\",\"pos\":[1.5,1.5,-10],\"rot\":[0,0,0,1],\"half\":[1.2,1.5,0.6]}]}";
        r.True("live box resize HTTP ok", call("POST", "/scene/update", upd, status, resp) && status == 200);
        r.True("live box update triggered rebuildBoxes hook", boxRebuilds == 1);
        RayHit hitTall;
        sim.Physics().Raycast({1.5f, 5.0f, -10.0f}, {1.5f, 0.2f, -10.0f}, hitTall, Layer::Static);
        r.True("resized test_level box collides", hitTall.hit);
        r.Near("resized test_level box top y", hitTall.point.y, 3.0f, 0.05f, "m");
        r.True("live box delete HTTP ok", call("DELETE", "/scene/entity/" + obsGuid, "", status, resp) && status == 200);
        RayHit missDel;
        sim.Physics().Raycast({1.5f, 5.0f, -10.0f}, {1.5f, 0.2f, -10.0f}, missDel, Layer::Static);
        r.True("deleted test_level box collider removed", !missDel.hit);

        // 5. Live HTTP cloud create, update, and delete
        const size_t baseClouds = sim.GetLevel().clouds.size();
        const std::string addCloud =
            "{\"updates\":[{\"kind\":\"cloud\",\"guid\":\"cloud-live-test\",\"bank\":true,"
            "\"min\":[-10,0,-10],\"max\":[10,16,10],\"coverage\":0.9,\"density\":0.15,\"billow\":50}]}";
        r.True("live cloud create HTTP ok", call("POST", "/scene/update", addCloud, status, resp) && status == 200);
        r.True("live cloud added to level", sim.GetLevel().clouds.size() == baseClouds + 1);
        r.Near("live cloud density", sim.GetLevel().clouds.back().density, 0.15f, 1e-3f, "");
        r.True("live cloud delete HTTP ok", call("DELETE", "/scene/entity/cloud-live-test", "", status, resp) && status == 200);
        r.True("live cloud removed from level", sim.GetLevel().clouds.size() == baseClouds);
        server.Stop();
    }
}

// Live creation from Blender while the game runs: a new box and a new light appear, the pause and
// quit routes reach the game loop, and bad requests are refused without changing the level.
void SceneLiveCreateAndControl(Simulation& sim, Report& r) {
    SimOptions opt = sim.Options();
    opt.level      = "scene:maps/blender_demo/scene.json";
    opt.spawnNpcs = opt.spawnProps = opt.spawnCars = false;
    std::string err;
    r.True("live create sim init ok", sim.Init(opt, &err));
    if (!sim.GetLevel().scene) return;
    DevServer           server;
    bool                paused = false, quitAsked = false;
    int                 boxRebuilds = 0;
    LiveEditRenderHooks hooks;
    hooks.rebuildBoxes = [&]() { ++boxRebuilds; };
    hooks.setPaused    = [&](bool p) { paused = p; };
    hooks.isPaused     = [&]() { return paused; };
    hooks.quit         = [&]() { quitAsked = true; };
    MapLiveEdit live(sim, std::move(hooks));
    live.Mount(server);
    r.True("live create server started", server.Start(0, "127.0.0.1", &err));
    const uint16_t port = server.Port();
    auto call = [&](const std::string& method, const std::string& path, const std::string& body, int& status, std::string& resp) {
        std::atomic<bool> done{false};
        bool              ok = false;
        std::thread       t([&] {
            ok = HttpClientRequest("127.0.0.1", port, method, path, body, status, resp);
            done.store(true, std::memory_order_release);
        });
        while (!done.load(std::memory_order_acquire)) {
            server.DrainMainThread();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        t.join();
        return ok;
    };
    int         status = 0;
    std::string resp;
    Json        j;
    const size_t boxes0 = sim.GetLevel().boxes.size(), lights0 = sim.GetLevel().lights.size();

    // A box made in Blender: it exists, collides at its top and the renderer is told.
    const std::string addBox = "{\"updates\":[{\"kind\":\"box\",\"guid\":\"box-live-new\",\"pos\":[30,1,30],\"rot\":[0,0,0,1],\"half\":[1,1,1],\"color\":[0.2,0.4,0.8]}]}";
    r.True("live new box HTTP ok", call("POST", "/scene/update", addBox, status, resp) && status == 200);
    r.True("live new box added", sim.GetLevel().boxes.size() == boxes0 + 1);
    r.True("live new box told the renderer", boxRebuilds >= 1);
    RayHit hit;
    sim.Physics().Raycast({30.0f, 6.0f, 30.0f}, {30.0f, -1.0f, 30.0f}, hit, Layer::Static);
    r.True("live new box collides", hit.hit);
    r.Near("live new box top y", hit.hit ? hit.point.y : -9.0f, 2.0f, 0.03f, "m");
    // Moving it again uses the same record (no second box).
    const std::string moveBox = "{\"updates\":[{\"kind\":\"box\",\"guid\":\"box-live-new\",\"pos\":[30,2,30],\"rot\":[0,0,0,1],\"half\":[1,1,1]}]}";
    r.True("live new box move HTTP ok", call("POST", "/scene/update", moveBox, status, resp) && status == 200);
    r.True("live new box still one record", sim.GetLevel().boxes.size() == boxes0 + 1);
    RayHit hit2;
    sim.Physics().Raycast({30.0f, 6.0f, 30.0f}, {30.0f, -1.0f, 30.0f}, hit2, Layer::Static);
    r.Near("live moved box top y", hit2.hit ? hit2.point.y : -9.0f, 3.0f, 0.03f, "m");
    r.True("live new box delete HTTP ok", call("DELETE", "/scene/entity/box-live-new", "", status, resp) && status == 200);
    RayHit miss;
    sim.Physics().Raycast({30.0f, 6.0f, 30.0f}, {30.0f, -1.0f, 30.0f}, miss, Layer::Static);
    r.True("live deleted new box no longer collides", !miss.hit || miss.point.y < 0.5f);

    // A light made in Blender.
    const std::string addLight = "{\"updates\":[{\"kind\":\"light\",\"guid\":\"light-live-new\",\"pos\":[0,3,0],\"color\":[1,0.9,0.8],\"intensity\":4,\"range\":9,\"cone\":30,\"dir\":[0,-1,0]}]}";
    r.True("live new light HTTP ok", call("POST", "/scene/update", addLight, status, resp) && status == 200);
    r.True("live new light added", sim.GetLevel().lights.size() == lights0 + 1);
    r.Near("live new light cone (degrees)", sim.GetLevel().lights.empty() ? 0.0f : sim.GetLevel().lights.back().cone, 30.0f, 1e-3f, "deg");

    // Unhappy paths: broken JSON, unknown entity, update without guid.
    r.True("bad JSON refused with 400", call("POST", "/scene/update", "{not json", status, resp) && status == 400);
    r.True("delete of unknown guid is 404", call("DELETE", "/scene/entity/no-such-thing", "", status, resp) && status == 404);
    r.True("update without guid applies nothing",
           call("POST", "/scene/update", "{\"updates\":[{\"kind\":\"box\",\"pos\":[0,0,0]}]}", status, resp) && Json::Parse(resp, j) && j["applied"].Int() == 0);
    r.True("level unchanged by refused requests", sim.GetLevel().boxes.size() == boxes0 + 1 && sim.GetLevel().lights.size() == lights0 + 1);

    // Game control: pause toggles, explicit value, state, quit.
    r.True("pause toggles on", call("POST", "/game/pause", "", status, resp) && status == 200 && paused);
    r.True("pause set false", call("POST", "/game/pause", "{\"paused\":false}", status, resp) && status == 200 && !paused);
    r.True("game state reports the player", call("GET", "/game/state", "", status, resp) && Json::Parse(resp, j) && j["player"].Items().size() == 3);
    r.True("quit reaches the game loop", call("POST", "/game/quit", "", status, resp) && status == 200 && quitAsked);
    // Navmesh and cover for the editor's debug view. The police grid is built from boxes only: the
    // demo's floor is a mesh, so it has none until a floor box is made (live, as Blender would).
    r.True("debug nav HTTP ok", call("GET", "/debug/nav?cell=1", "", status, resp) && status == 200 && Json::Parse(resp, j));
    r.True("debug nav: mesh floor gives no cells", j["cells"].Items().empty());
    const std::string addFloor = "{\"updates\":[{\"kind\":\"box\",\"guid\":\"box-nav-floor\",\"pos\":[40,-0.25,40],\"rot\":[0,0,0,1],\"half\":[10,0.25,10]}]}";
    r.True("debug nav floor box HTTP ok", call("POST", "/scene/update", addFloor, status, resp) && status == 200);
    r.True("debug nav HTTP ok with floor", call("GET", "/debug/nav?cell=1", "", status, resp) && status == 200 && Json::Parse(resp, j));
    r.True("debug nav has walkable cells", j["cells"].Items().size() > 300);
    r.True("debug nav reports its cell", std::abs(j["cell"].Float(0.0f) - 1.0f) < 1e-3f);
    r.True("debug nav cell clamped", call("GET", "/debug/nav?cell=99", "", status, resp) && Json::Parse(resp, j) && std::abs(j["cell"].Float(0.0f) - 4.0f) < 1e-3f);
    server.Stop();

    // Without game hooks (headless server) pause is refused, not ignored.
    DevServer   bare;
    MapLiveEdit liveBare(sim);
    liveBare.Mount(bare);
    r.True("bare server started", bare.Start(0, "127.0.0.1", &err));
    const uint16_t barePort = bare.Port();
    std::atomic<bool> done{false};
    bool              ok = false;
    std::thread       t([&] {
        ok = HttpClientRequest("127.0.0.1", barePort, "POST", "/game/pause", "", status, resp);
        done.store(true);
    });
    while (!done.load()) {
        bare.DrainMainThread();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    t.join();
    r.True("pause without a game loop is 503", ok && status == 503);
    bare.Stop();
}

}  // namespace

// loco_tests serve-scene <scene.json> [port] [seconds]: a headless game holding the map with the
// live-edit server, for the Blender add-on's sync checks (tools/blender/tests/live_sync.py).
// Prints "## serve-scene ready port=N" and then, per applied request batch, nothing; ends after
// [seconds] (default 120) or on POST /game/quit.
int RunServeScene(int argc, char** argv) {
    using namespace loco;
    if (argc < 3) {
        std::puts("usage: loco_tests serve-scene <scene.json> [port] [seconds]");
        return 1;
    }
    Simulation sim;
    SimOptions opt;
    opt.level      = std::string("scene:") + argv[2];
    opt.spawnNpcs  = false;
    opt.spawnProps = false;
    opt.spawnCars  = false;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::printf("## FAIL serve-scene init: %s\n", err.c_str());
        return 1;
    }
    const int   port    = argc > 3 ? std::atoi(argv[3]) : 7890;
    const float seconds = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 120.0f;
    bool        quit = false, paused = false;
    DevServer   server;
    LiveEditRenderHooks hooks;
    hooks.setPaused = [&](bool p) { paused = p; };
    hooks.isPaused  = [&]() { return paused; };
    hooks.quit      = [&]() { quit = true; };
    MapLiveEdit live(sim, std::move(hooks));
    live.Mount(server);
    if (!server.Start(static_cast<uint16_t>(port), "127.0.0.1", &err)) {
        std::printf("## FAIL serve-scene: %s\n", err.c_str());
        return 1;
    }
    std::printf("## serve-scene ready port=%u boxes=%zu instances=%zu\n", server.Port(), sim.GetLevel().boxes.size(),
                sim.GetLevel().scene ? sim.GetLevel().scene->instances.size() : size_t(0));
    std::fflush(stdout);
    // A game frame at 60 Hz: drain the requests once per frame, as GameLayer does.
    const auto start = std::chrono::steady_clock::now();
    while (!quit && std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count() < seconds) {
        server.DrainMainThread();
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
    server.Stop();
    std::printf("## serve-scene stopped (%s)\n", quit ? "quit" : "time");
    return 0;
}

namespace {

// Terrain sculpted in Blender while the game runs: the map read again (as Blender's live sync asks
// after each edit), the player kept where it stood, or on top of ground raised over it there.
void SceneLiveTerrain(Simulation& sim, Report& r) {
    const fs::path  from = AssetPath("maps/terrain_demo");
    const fs::path  work = fs::temp_directory_path() / "loco_live_terrain";
    std::error_code ec;
    fs::remove_all(work, ec);
    fs::create_directories(work, ec);
    for (const auto& e : fs::directory_iterator(from, ec)) {
        if (e.path().extension() == ".blend" || e.path().filename() == "exported_map") continue;
        fs::copy(e.path(), work / e.path().filename(), fs::copy_options::recursive, ec);
    }
    SimOptions opt = sim.Options();
    opt.level      = "scene:" + (work / "scene.json").string();
    opt.spawnNpcs = false, opt.spawnProps = false, opt.spawnCars = false;
    std::string err;
    r.True("a copy of the terrain demo loads", sim.Init(opt, &err) && !sim.GetLevel().fields.empty());
    if (sim.GetLevel().fields.empty()) return;
    fs::path heights;
    for (const auto& e : fs::directory_iterator(work / "terrain", ec))
        if (e.path().extension() == ".r32") heights = e.path();
    const LevelHeightfield field = sim.GetLevel().fields[0];  // (its grid; the heights are read again)
    // Raises (lowers) the ground by `by` m within `radius` m of (x, z), in the file the map reads.
    auto shape = [&](float x, float z, float by, float radius) {
        std::vector<float> h(static_cast<size_t>(field.columns) * static_cast<size_t>(field.rows));
        if (std::FILE* f = std::fopen(heights.string().c_str(), "rb")) std::fread(h.data(), sizeof(float), h.size(), f), std::fclose(f);
        for (int j = 0; j < field.rows; ++j)
            for (int i = 0; i < field.columns; ++i)
                if (std::hypot(field.corner.x + static_cast<float>(i) * field.spacing - x, field.corner.y + static_cast<float>(j) * field.spacing - z) < radius)
                    h[static_cast<size_t>(j) * field.columns + i] += by;
        if (std::FILE* f = std::fopen(heights.string().c_str(), "wb")) std::fwrite(h.data(), sizeof(float), h.size(), f), std::fclose(f);
    };
    DevServer   server;
    MapLiveEdit live(sim);
    live.Mount(server);
    r.True("dev server started", server.Start(0, "127.0.0.1", &err));
    // POST /scene/reload as Blender sends it, the main thread draining the server meanwhile.
    auto reload = [&](bool keepPlayer) {
        std::atomic<bool> done{false};
        bool              ok     = false;
        int               status = 0;
        std::string       resp;
        std::thread       t([&] {
            ok = HttpClientRequest("127.0.0.1", server.Port(), "POST", keepPlayer ? "/scene/reload?keepPlayer=1" : "/scene/reload", "{}", status, resp);
            done.store(true, std::memory_order_release);
        });
        while (!done.load(std::memory_order_acquire)) {
            server.DrainMainThread();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        t.join();
        return ok && status == 200;
    };
    auto ground = [&](const glm::vec3& p) { return sim.GetLevel().fields[0].Height(p.x, p.z); };

    kit::Run(sim, 1.0f, nullptr);
    const glm::vec3 stood = sim.Player().Position();
    const float     low   = ground(stood);
    r.Near("standing on the terrain", stood.y, low, 0.15f, "m");
    shape(stood.x, stood.z, 3.0f, 4.0f);
    r.True("a hill raised 3 m where the player stands: the map read again", reload(true));
    r.Near("... the player put on top of it, not left under it", sim.Player().Position().y, low + 3.0f, 0.1f, "m");
    kit::Run(sim, 1.5f, nullptr);
    r.Near("... and it stays there", sim.Player().Position().y, low + 3.0f, 0.15f, "m");
    const glm::vec3 onHill = sim.Player().Position();
    r.True("nothing changed: read again", reload(true));
    r.Max("... the player where it stood", glm::distance(sim.Player().Position(), onHill), 0.05f, "m");
    shape(stood.x + 12.0f, stood.z + 12.0f, 5.0f, 3.0f);
    r.True("a hill raised 17 m away", reload(true));
    r.Max("... the player where it stood", glm::distance(sim.Player().Position(), onHill), 0.05f, "m");
    shape(stood.x, stood.z, -3.0f, 4.0f);
    r.True("the hill under the player lowered again", reload(true));
    r.Near("... the player down with it, not left in the air", sim.Player().Position().y, low, 0.1f, "m");
    kit::Run(sim, 1.0f, nullptr);
    r.Near("... and it stays there", sim.Player().Position().y, low, 0.15f, "m");
    const glm::vec3 jump(stood.x, low + 2.0f, stood.z);  // (off the ground: a jump, a box)
    sim.TeleportPlayer(jump, 0.0f);
    r.True("the player 2 m over the terrain: read again", reload(true));
    r.Max("... left where it was", glm::distance(sim.Player().Position(), jump), 0.05f, "m");
    const glm::vec3 off(field.corner.x - 30.0f, 6.0f, field.corner.y - 30.0f);
    sim.TeleportPlayer(off, 0.0f);
    r.True("the player off the field: read again", reload(true));
    r.Max("... left where it was", glm::distance(sim.Player().Position(), off), 0.05f, "m");
    r.True("not keeping the player", reload(false));
    r.Max("... back at the map's start", glm::distance(sim.Player().Position(), sim.GetLevel().playerSpawn), 0.3f, "m");
    server.Stop();
    fs::remove_all(work, ec);
}

}  // namespace

std::vector<kit::Scenario> SceneScenarios() {
    return {
        {"scene_roundtrip", SceneRoundTrip},
        {"scene_physics_mesh", ScenePhysicsMesh},
        {"scene_lod_interiors", SceneLodAndInteriors},
        {"scene_blender_demo", SceneBlenderDemo},
        {"scene_live_edit_http", SceneLiveEditHttp},
        {"scene_live_create", SceneLiveCreateAndControl},
        {"scene_test_level_blend", SceneTestLevelBlend},
        {"scene_live_terrain", SceneLiveTerrain},
    };
}

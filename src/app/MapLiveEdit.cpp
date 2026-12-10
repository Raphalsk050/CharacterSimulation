#include "app/MapLiveEdit.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>

#include "sim/Cover.h"
#include "sim/Nav.h"
#include "world/SceneFormat.h"

namespace loco {

namespace {

glm::vec3 ReadVec3(const Json& j, const glm::vec3& fb = {0.0f, 0.0f, 0.0f}) {
    const auto& v = j.Items();
    return v.size() >= 3 ? glm::vec3(v[0].Float(fb.x), v[1].Float(fb.y), v[2].Float(fb.z)) : fb;
}

glm::quat ReadQuat(const Json& j, const glm::quat& fb = kQuatIdentity) {
    const auto& v = j.Items();
    if (v.size() < 4) return fb;
    glm::quat   q(v[3].Float(1.0f), v[0].Float(0.0f), v[1].Float(0.0f), v[2].Float(0.0f));
    const float len = glm::length(q);
    return len > 1e-6f ? q / len : fb;
}

Json WriteVec3(const glm::vec3& v) {
    Json a = Json::Array();
    a.Push(Json(v.x));
    a.Push(Json(v.y));
    a.Push(Json(v.z));
    return a;
}

Json WriteQuat(const glm::quat& q) {
    Json a = Json::Array();
    a.Push(Json(q.x));
    a.Push(Json(q.y));
    a.Push(Json(q.z));
    a.Push(Json(q.w));
    return a;
}

}  // namespace

MapLiveEdit::MapLiveEdit(Simulation& sim, LiveEditRenderHooks hooks) : sim_(sim), hooks_(std::move(hooks)) {}

void MapLiveEdit::Mount(DevServer& server) {
    server.Route("GET", "/health", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleHealth(req); });
    });
    server.Route("GET", "/scene", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleGetScene(req); });
    });
    server.Route("POST", "/scene/update", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleUpdate(req); });
    });
    server.Route("PUT", "/scene/update", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleUpdate(req); });
    });
    server.Route("POST", "/scene/spawn", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleSpawn(req); });
    });
    server.Route("POST", "/scene/archetype", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleArchetype(req); });
    });
    server.Route("DELETE", "/scene/entity/*", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleDelete(req); });
    });
    server.Route("POST", "/scene/reload", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleReload(req); });
    });
    server.Route("POST", "/scene/sky", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleSky(req); });
    });
    server.Route("GET", "/camera", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleGetCamera(req); });
    });
    server.Route("POST", "/camera", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleSetCamera(req); });
    });
    server.Route("GET", "/game/state", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleGameState(req); });
    });
    server.Route("POST", "/game/pause", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleGamePause(req); });
    });
    server.Route("POST", "/game/quit", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleGameQuit(req); });
    });
    server.Route("GET", "/debug/nav", [&server, this](const HttpRequest& req) {
        return server.ExecuteOnMainThread([this, req] { return HandleDebugNav(req); }, 60000);
    });
    server.Route("GET", "/scene/outgoing", [this](const HttpRequest& req) { return HandleGetOutgoing(req); });
    server.Route("POST", "/scene/outgoing", [this](const HttpRequest& req) { return HandlePostOutgoing(req); });
}

void MapLiveEdit::PushOutgoing(const OutgoingChange& change) {
    std::lock_guard<std::mutex> lock(outgoingMu_);
    for (auto& existing : outgoing_) {
        if (existing.guid == change.guid) {
            existing = change;
            return;
        }
    }
    outgoing_.push_back(change);
}

HttpResponse MapLiveEdit::HandleHealth(const HttpRequest&) {
    const Level&      lvl = sim_.GetLevel();
    const LevelScene* sc  = lvl.scene.get();
    Json              j   = Json::Object();
    j.Set("ok", Json(true));
    j.Set("level", Json(sc ? sc->name : (sim_.Options().level.empty() ? std::string("test") : sim_.Options().level)));
    j.Set("hasScene", Json(sc != nullptr));
    if (sc) j.Set("baseDir", Json(sc->baseDir));
    j.Set("instances", Json(static_cast<double>(sc ? sc->instances.size() : 0)));
    j.Set("archetypes", Json(static_cast<double>(sc ? sc->archetypes.size() : 0)));
    j.Set("interiors", Json(static_cast<double>(sc ? sc->interiors.size() : 0)));
    j.Set("lights", Json(static_cast<double>(lvl.lights.size())));
    j.Set("revision", Json(static_cast<double>(sc ? sc->revision : 0)));
    return HttpResponse::Json(j.Dump());
}

HttpResponse MapLiveEdit::HandleGetScene(const HttpRequest&) {
    const Level& lvl = sim_.GetLevel();
    Json         j   = SaveSceneToJson(lvl);
    j.Set("ok", Json(true));
    if (lvl.scene) j.Set("revision", Json(static_cast<double>(lvl.scene->revision)));
    if (hooks_.sceneStats) j.Set("renderStats", hooks_.sceneStats());
    return HttpResponse::Json(j.Dump());
}

bool MapLiveEdit::ApplySingleUpdate(const Json& item, std::string& outGuid) {
    if (!item.IsObject()) return false;
    const std::string guid = item["guid"].Str();
    const std::string kind = item["kind"].Str("instance");
    outGuid                = guid;
    if (guid.empty()) return false;

    Level&      lvl = sim_.GetLevel();
    LevelScene* sc  = lvl.scene.get();
    if (!sc) return false;

    if (kind == "light") {
        int li = sc->FindLightIndex(guid);
        if (li < 0) {
            // A light made in Blender while the game runs.
            if (sc->lightGuids.size() != lvl.lights.size()) return false;
            lvl.lights.push_back(LevelLight{});
            sc->lightGuids.push_back(guid);
            li = static_cast<int>(lvl.lights.size()) - 1;
        }
        if (static_cast<size_t>(li) >= lvl.lights.size()) return false;
        LevelLight& l = lvl.lights[static_cast<size_t>(li)];
        if (item.Has("pos")) l.pos = ReadVec3(item["pos"], l.pos);
        if (item.Has("color")) l.color = ReadVec3(item["color"], l.color);
        if (item.Has("intensity")) l.intensity = item["intensity"].Float(l.intensity);
        if (item.Has("range")) l.range = item["range"].Float(l.range);
        if (item.Has("dir")) l.dir = ReadVec3(item["dir"], l.dir);
        if (item.Has("cone")) l.cone = item["cone"].Float(l.cone);
        if (item.Has("haze")) l.haze = item["haze"].Float(l.haze);
        ++sc->revision;
        return true;
    }

    if (kind == "portal") {
        for (SceneInterior& interior : sc->interiors) {
            for (ScenePortal& p : interior.portals) {
                if (p.guid != guid) continue;
                if (item.Has("enabled")) p.enabled = item["enabled"].Bool(p.enabled);
                if (item.Has("fadeDistance")) p.fadeDistance = item["fadeDistance"].Float(p.fadeDistance);
                if (item.Has("oneWay")) p.oneWay = item["oneWay"].Bool(p.oneWay);
                ++sc->revision;
                return true;
            }
        }
        return false;
    }

    if (kind == "cloud") {
        int ci = sc->FindCloudIndex(guid);
        if (ci < 0) {
            // Live-create new cloud volume / sky layer on the fly!
            LevelClouds c;
            c.bank = item["bank"].Bool(true);
            lvl.clouds.push_back(c);
            sc->cloudGuids.push_back(guid);
            ci = static_cast<int>(lvl.clouds.size()) - 1;
        }
        if (static_cast<size_t>(ci) >= lvl.clouds.size()) return false;
        LevelClouds& c = lvl.clouds[static_cast<size_t>(ci)];
        if (item.Has("bank")) c.bank = item["bank"].Bool(c.bank);
        if (item.Has("min")) c.min = ReadVec3(item["min"], c.min);
        if (item.Has("max")) c.max = ReadVec3(item["max"], c.max);
        if (item.Has("coverage")) c.coverage = item["coverage"].Float(c.coverage);
        if (item.Has("density")) c.density = item["density"].Float(c.density);
        if (item.Has("billow")) c.billow = item["billow"].Float(c.billow);
        if (item.Has("wind")) c.wind = ReadVec3(item["wind"], c.wind);
        if (item.Has("seed")) c.seed = item["seed"].Float(c.seed);
        if (item.Has("visible") && !item["visible"].Bool(true)) c.density = 0.0f;
        ++sc->revision;
        return true;
    }

    if (kind == "box") {
        int  bi          = sc->FindBoxIndex(guid);
        bool rebuildBody = false;
        if (bi < 0) {
            // A box made (or duplicated) in Blender while the game runs.
            if (sc->boxGuids.size() != lvl.boxes.size()) return false;
            LevelBox nb;
            nb.half    = {0.5f, 0.5f, 0.5f};
            nb.surface = SurfaceFromName(item["surface"].Str("concrete"));
            nb.walkway = item["walkway"].Bool(false);
            lvl.boxes.push_back(nb);
            sc->boxGuids.push_back(guid);
            bi          = static_cast<int>(lvl.boxes.size()) - 1;
            rebuildBody = true;
        }
        if (static_cast<size_t>(bi) >= lvl.boxes.size()) return false;
        LevelBox& b = lvl.boxes[static_cast<size_t>(bi)];
        if (b.body < 0 && b.collide && b.visible) rebuildBody = true;
        if (item.Has("pos")) b.center = ReadVec3(item["pos"], b.center);
        if (item.Has("rot")) b.rot = ReadQuat(item["rot"], b.rot);
        if (item.Has("half")) {
            const glm::vec3 nh = glm::max(ReadVec3(item["half"], b.half), glm::vec3(0.002f));
            if (glm::length(nh - b.half) > 1e-4f) {
                b.half      = nh;
                rebuildBody = true;
            }
        }
        if (item.Has("color")) b.color = ReadVec3(item["color"], b.color);
        if (item.Has("visible")) {
            const bool nv = item["visible"].Bool(b.visible);
            if (nv != b.visible) {
                b.visible   = nv;
                rebuildBody = true;
            }
        }
        if (item.Has("collide")) {
            const bool nc = item["collide"].Bool(b.collide);
            if (nc != b.collide) {
                b.collide   = nc;
                rebuildBody = true;
            }
        }
        if (item.Has("climbable")) {
            const bool ncl = item["climbable"].Bool(b.climbable);
            if (ncl != b.climbable) {
                b.climbable = ncl;
                rebuildBody = true;
            }
        }
        if (rebuildBody) {
            if (b.body >= 0) {
                sim_.Physics().RemoveBody(b.body);
                b.body = -1;
            }
            if (b.collide && b.visible) {
                ShapeDesc s;
                s.type = ShapeDesc::Box;
                s.half = b.half;
                b.body = sim_.Physics().AddBody(s, {b.center, b.rot}, 0.0f, b.walkway ? Layer::Walkway : Layer::Static, Layer::All,
                                                {BodyKind::World, -1, -1, !b.climbable}, b.friction, 0.05f);
            }
        } else if (b.body >= 0) {
            sim_.Physics().SetPose(b.body, {b.center, b.rot});
        }
        ++sc->revision;
        return true;
    }

    const int idx = sc->FindInstanceIndex(guid);
    if (idx < 0) return false;
    SceneInstance& inst  = sc->instances[static_cast<size_t>(idx)];
    const glm::vec3 pos  = item.Has("pos") ? ReadVec3(item["pos"], inst.pos) : inst.pos;
    const glm::quat rot  = item.Has("rot") ? ReadQuat(item["rot"], inst.rot) : inst.rot;
    const glm::vec3 scl  = item.Has("scale") ? ReadVec3(item["scale"], inst.scale) : inst.scale;

    bool rebuildBody = false;
    if (item.Has("visible")) {
        const bool v = item["visible"].Bool(inst.visible);
        if (v != inst.visible) {
            inst.visible = v;
            rebuildBody  = true;
        }
    }
    if (item.Has("collide")) {
        const bool c = item["collide"].Bool(inst.collide);
        if (c != inst.collide) {
            inst.collide = c;
            rebuildBody  = true;
        }
    }
    if (item.Has("lodBias")) inst.lodBias = std::max(item["lodBias"].Float(inst.lodBias), 0.05f);
    if (item.Has("lodDistOverride")) inst.lodDistOverride = std::max(item["lodDistOverride"].Float(inst.lodDistOverride), 0.0f);
    if (item.Has("castShadows")) inst.castShadows = item["castShadows"].Bool(inst.castShadows);
    if (item.Has("room")) inst.room = item["room"].Str();

    sim_.UpdateSceneInstanceTransform(guid, pos, rot, scl);
    if (rebuildBody) sim_.BuildSceneInstanceBody(static_cast<size_t>(idx));
    if (hooks_.syncInstance) hooks_.syncInstance(guid);
    return true;
}

HttpResponse MapLiveEdit::HandleUpdate(const HttpRequest& req) {
    Json        body;
    std::string err;
    if (!Json::Parse(req.body, body, &err)) return HttpResponse::Error(400, "invalid JSON: " + err);

    int  applied    = 0;
    bool boxesDirty = false;
    Json updated    = Json::Array();
    if (body.Has("updates") && body["updates"].IsArray()) {
        for (const Json& item : body["updates"].Items()) {
            std::string guid;
            if (ApplySingleUpdate(item, guid)) {
                ++applied;
                if (item["kind"].Str("instance") == "box") boxesDirty = true;
                updated.Push(Json(guid));
            }
        }
    } else {
        std::string guid;
        if (ApplySingleUpdate(body, guid)) {
            ++applied;
            if (body["kind"].Str("instance") == "box") boxesDirty = true;
            updated.Push(Json(guid));
        }
    }
    if (boxesDirty && hooks_.rebuildBoxes) hooks_.rebuildBoxes();

    Json res = Json::Object();
    res.Set("ok", Json(true));
    res.Set("applied", Json(static_cast<double>(applied)));
    res.Set("guids", std::move(updated));
    if (const LevelScene* sc = sim_.GetLevel().scene.get()) res.Set("revision", Json(static_cast<double>(sc->revision)));
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandleSpawn(const HttpRequest& req) {
    Json        body;
    std::string err;
    if (!Json::Parse(req.body, body, &err) || !body.IsObject()) return HttpResponse::Error(400, "invalid JSON: " + err);

    LevelScene* sc = sim_.GetLevel().scene.get();
    if (!sc) return HttpResponse::Error(400, "active level has no LevelScene");

    const std::string archId = body["archetype"].Str();
    if (!sc->FindArchetype(archId)) return HttpResponse::Error(404, "unknown archetype: " + archId);

    SceneInstance inst;
    inst.guid            = body["guid"].Str();
    if (inst.guid.empty()) inst.guid = "live_" + std::to_string(sc->instances.size() + 1);
    if (sc->FindInstance(inst.guid)) return HttpResponse::Error(400, "duplicate guid: " + inst.guid);
    inst.name            = body["name"].Str(archId);
    inst.archetype       = archId;
    inst.pos             = ReadVec3(body["pos"]);
    inst.rot             = ReadQuat(body["rot"]);
    inst.scale           = ReadVec3(body["scale"], {1.0f, 1.0f, 1.0f});
    inst.lodBias         = body["lodBias"].Float(1.0f);
    inst.lodDistOverride = body["lodDistOverride"].Float(0.0f);
    inst.room            = body["room"].Str();
    inst.visible         = body["visible"].Bool(true);
    inst.collide         = body["collide"].Bool(true);
    inst.climbable       = body["climbable"].Bool(true);
    inst.castShadows     = body["castShadows"].Bool(true);

    const size_t idx = sc->instances.size();
    sc->instances.push_back(std::move(inst));
    sim_.BuildSceneInstanceBody(idx);
    ++sc->revision;

    Json res = Json::Object();
    res.Set("ok", Json(true));
    res.Set("guid", Json(sc->instances[idx].guid));
    res.Set("body", Json(static_cast<double>(sc->instances[idx].body)));
    res.Set("revision", Json(static_cast<double>(sc->revision)));
    return HttpResponse::Json(res.Dump(), 201);
}

HttpResponse MapLiveEdit::HandleArchetype(const HttpRequest& req) {
    Json        body;
    std::string err;
    if (!Json::Parse(req.body, body, &err) || !body.IsObject()) return HttpResponse::Error(400, "invalid JSON: " + err);

    LevelScene* sc = sim_.GetLevel().scene.get();
    if (!sc) return HttpResponse::Error(400, "active level has no LevelScene");

    const std::string id = body["id"].Str();
    if (id.empty()) return HttpResponse::Error(400, "missing archetype id");

    SceneArchetype a;
    a.id        = id;
    a.source    = body["source"].Str();
    a.surface   = SurfaceFromName(body["surface"].Str("concrete"));
    a.climbable = body["climbable"].Bool(true);
    a.boundsMin = ReadVec3(body["boundsMin"]);
    a.boundsMax = ReadVec3(body["boundsMax"]);
    for (const Json& jl : body["lods"].Items()) {
        SceneLodEntry e;
        e.level    = LodLevelFromName(jl["level"].Str("HD"));
        e.mesh     = jl["mesh"].Str();
        e.meta     = jl["meta"].Str();
        e.distance = jl["distance"].Float(0.0f);
        a.lods.push_back(std::move(e));
    }
    if (body["collider"].IsObject()) {
        const Json& jc  = body["collider"];
        const std::string k = jc["kind"].Str("mesh");
        if (k == "none") a.collider.kind = SceneCollider::Kind::None;
        else if (k == "box") a.collider.kind = SceneCollider::Kind::Box;
        else if (k == "compound") a.collider.kind = SceneCollider::Kind::Compound;
        else a.collider.kind = SceneCollider::Kind::Mesh;
        a.collider.mesh = jc["mesh"].Str("@hd");
        for (const Json& jp : jc["parts"].Items()) {
            ShapeDesc::CompoundChild ch;
            ch.kind      = ShapeDesc::CompoundChild::Box;
            ch.local.pos = ReadVec3(jp["pos"]);
            ch.local.rot = ReadQuat(jp["rot"]);
            ch.half      = ReadVec3(jp["half"], {0.5f, 0.5f, 0.5f});
            a.collider.parts.push_back(std::move(ch));
        }
    } else {
        a.collider.kind = SceneCollider::Kind::Mesh;
        a.collider.mesh = "@hd";
    }

    SceneArchetype* existing = sc->FindArchetype(id);
    if (existing) *existing = std::move(a);
    else sc->archetypes.push_back(std::move(a));

    // Rebuild physics colliders for any existing instances using this archetype, and refresh GPU cache.
    for (size_t i = 0; i < sc->instances.size(); ++i) {
        if (sc->instances[i].archetype == id) sim_.BuildSceneInstanceBody(i);
    }
    ++sc->revision;
    if (hooks_.rebuildScene) hooks_.rebuildScene();

    Json res = Json::Object();
    res.Set("ok", Json(true));
    res.Set("id", Json(id));
    res.Set("revision", Json(static_cast<double>(sc->revision)));
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandleDelete(const HttpRequest& req) {
    constexpr const char* kPrefix = "/scene/entity/";
    const std::string     guid    = req.path.size() > std::strlen(kPrefix) ? req.path.substr(std::strlen(kPrefix)) : std::string();
    if (guid.empty()) return HttpResponse::Error(400, "missing guid in path");

    LevelScene* sc = sim_.GetLevel().scene.get();
    if (!sc) return HttpResponse::Error(400, "active level has no LevelScene");

    const int idx = sc->FindInstanceIndex(guid);
    if (idx >= 0) {
        sim_.RemoveSceneInstanceBody(static_cast<size_t>(idx));
        sc->instances.erase(sc->instances.begin() + idx);
        ++sc->revision;
    } else {
        const int bi = sc->FindBoxIndex(guid);
        if (bi >= 0 && static_cast<size_t>(bi) < sim_.GetLevel().boxes.size()) {
            LevelBox& b = sim_.GetLevel().boxes[static_cast<size_t>(bi)];
            if (b.body >= 0) {
                sim_.Physics().RemoveBody(b.body);
                b.body = -1;
            }
            b.visible = false;
            b.collide = false;
            ++sc->revision;
            if (hooks_.rebuildBoxes) hooks_.rebuildBoxes();
        } else {
            const int ci = sc->FindCloudIndex(guid);
            if (ci < 0 || static_cast<size_t>(ci) >= sim_.GetLevel().clouds.size()) return HttpResponse::Error(404, "guid not found: " + guid);
            sim_.GetLevel().clouds.erase(sim_.GetLevel().clouds.begin() + ci);
            sc->cloudGuids.erase(sc->cloudGuids.begin() + ci);
            ++sc->revision;
        }
    }

    Json res = Json::Object();
    res.Set("ok", Json(true));
    res.Set("deleted", Json(guid));
    res.Set("revision", Json(static_cast<double>(sc->revision)));
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandleReload(const HttpRequest& req) {
    const bool      keepPlayer = req.query.find("keepPlayer=1") != std::string::npos;
    const glm::vec3 savedPos   = sim_.Player().Position();
    const float     savedYaw   = sim_.Camera().Yaw();
    std::string     err;
    // The terrain's height under the player (-inf off every terrain): a terrain sculpted where it
    // stands comes back higher or lower.
    auto terrainAt = [&](const glm::vec3& p) {
        float top = -std::numeric_limits<float>::infinity();
        for (const LevelHeightfield& f : sim_.GetLevel().fields)
            if (f.Covers(p.x, p.z)) top = std::max(top, f.Height(p.x, p.z));
        return top;
    };
    const float before = terrainAt(savedPos);
    if (!sim_.ReloadSceneFromDisk(&err)) return HttpResponse::Error(500, err);
    if (keepPlayer) {
        // Standing on the terrain: on it again, raised or lowered. Elsewhere (on a box, in a jump):
        // where it was, but never left under the ground to fall for ever.
        glm::vec3   feet = savedPos;
        const float now  = terrainAt(feet);
        if (std::isfinite(now)) feet.y = std::isfinite(before) && std::abs(savedPos.y - before) < 0.3f ? now + 0.02f : std::max(feet.y, now + 0.02f);
        sim_.TeleportPlayer(feet, savedYaw);
    }
    if (hooks_.rebuildFull) hooks_.rebuildFull();
    else if (hooks_.rebuildScene) hooks_.rebuildScene();

    Json res = Json::Object();
    res.Set("ok", Json(true));
    if (const LevelScene* sc = sim_.GetLevel().scene.get()) {
        res.Set("instances", Json(static_cast<double>(sc->instances.size())));
        res.Set("revision", Json(static_cast<double>(sc->revision)));
    }
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandleGetCamera(const HttpRequest&) {
    const ThirdPersonCamera& cam = sim_.Camera();
    Json                     j   = Json::Object();
    j.Set("ok", Json(true));
    j.Set("pos", WriteVec3(cam.Position()));
    j.Set("forward", WriteVec3(cam.Forward()));
    j.Set("yaw", Json(cam.Yaw()));
    j.Set("pitch", Json(cam.Pitch()));
    j.Set("fov", Json(cam.Fov()));
    return HttpResponse::Json(j.Dump());
}

HttpResponse MapLiveEdit::HandleSetCamera(const HttpRequest& req) {
    Json        body;
    std::string err;
    if (!Json::Parse(req.body, body, &err) || !body.IsObject()) return HttpResponse::Error(400, "invalid JSON: " + err);
    ThirdPersonCamera& cam = sim_.Camera();
    const float        yaw   = body["yaw"].Float(cam.Yaw());
    const float        pitch = body["pitch"].Float(cam.Pitch());
    cam.SetAngles(yaw, pitch);
    if (body.Has("pos")) {
        const glm::vec3 p = ReadVec3(body["pos"], sim_.Player().Position());
        sim_.TeleportPlayer(p, yaw);
    }
    Json res = Json::Object();
    res.Set("ok", Json(true));
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandleGameState(const HttpRequest&) {
    Json j = Json::Object();
    j.Set("ok", Json(true));
    j.Set("paused", Json(hooks_.isPaused ? hooks_.isPaused() : false));
    j.Set("player", WriteVec3(sim_.Player().Position()));
    j.Set("cameraPos", WriteVec3(sim_.Camera().Position()));
    j.Set("yaw", Json(sim_.Camera().Yaw()));
    j.Set("pitch", Json(sim_.Camera().Pitch()));
    if (const LevelScene* sc = sim_.GetLevel().scene.get()) j.Set("revision", Json(static_cast<double>(sc->revision)));
    return HttpResponse::Json(j.Dump());
}

// The sun, the sky and the day's clock, as the editor has them now (scene.json's sunAngles,
// sunIntensity, physicalSky, dayCycle): any of them, the rest left as they are. Into the level
// (so that a reload or a save keeps them) and from there into the picture.
HttpResponse MapLiveEdit::HandleSky(const HttpRequest& req) {
    Json        body;
    std::string err;
    if (!Json::Parse(req.body, body, &err) || !body.IsObject()) return HttpResponse::Error(400, "invalid JSON: " + err);
    Level& level = sim_.GetLevel();
    if (body["sunAngles"].IsArray() && body["sunAngles"].Items().size() >= 2) {
        const auto& a   = body["sunAngles"].Items();
        level.sunAngles = {a[0].Float(level.sunAngles.x), a[1].Float(level.sunAngles.y)};
    }
    if (body.Has("sunIntensity")) level.sunIntensity = std::max(body["sunIntensity"].Float(level.sunIntensity), 0.0f);
    if (body.Has("physicalSky")) level.physicalSky = body["physicalSky"].Bool(level.physicalSky);
    if (body["dayCycle"].IsObject()) {
        const Json& d         = body["dayCycle"];
        level.day.on          = d["on"].Bool(level.day.on);
        level.day.hour        = std::clamp(d["hour"].Float(level.day.hour), 0.0f, 24.0f);
        level.day.dayMinutes  = std::max(d["dayMinutes"].Float(level.day.dayMinutes), 0.01f);
    }
    if (hooks_.applySky) hooks_.applySky();
    Json j = Json::Object();
    j.Set("ok", Json(true));
    Json a = Json::Array();
    a.Push(Json(level.sunAngles.x));
    a.Push(Json(level.sunAngles.y));
    j.Set("sunAngles", std::move(a));
    j.Set("sunIntensity", Json(level.sunIntensity));
    j.Set("physicalSky", Json(level.physicalSky));
    j.Set("dayCycleOn", Json(level.day.on));
    j.Set("hour", Json(level.day.hour));
    return HttpResponse::Json(j.Dump());
}

HttpResponse MapLiveEdit::HandleGamePause(const HttpRequest& req) {
    if (!hooks_.setPaused || !hooks_.isPaused) return HttpResponse::Error(503, "no game loop to pause");
    Json body;
    bool want = !hooks_.isPaused();
    if (!req.body.empty() && Json::Parse(req.body, body) && body.IsObject() && body.Has("paused")) want = body["paused"].Bool(want);
    hooks_.setPaused(want);
    Json j = Json::Object();
    j.Set("ok", Json(true));
    j.Set("paused", Json(hooks_.isPaused()));
    return HttpResponse::Json(j.Dump());
}

HttpResponse MapLiveEdit::HandleGameQuit(const HttpRequest&) {
    if (!hooks_.quit) return HttpResponse::Error(503, "no game loop to quit");
    hooks_.quit();
    Json j = Json::Object();
    j.Set("ok", Json(true));
    return HttpResponse::Json(j.Dump());
}

// The walkable grid and the cover points the police would use on this map, built now by the same
// code (NavGrid, CoverMap), for the map editor to draw. ?cell=<m>: the spacing of the cells sent.
HttpResponse MapLiveEdit::HandleDebugNav(const HttpRequest& req) {
    const auto started = std::chrono::steady_clock::now();
    float      step    = 1.0f;
    if (const size_t at = req.query.find("cell="); at != std::string::npos) step = std::clamp(static_cast<float>(std::atof(req.query.c_str() + at + 5)), 0.25f, 4.0f);
    const Level& lvl = sim_.GetLevel();
    NavGrid      nav;
    nav.Build(lvl);
    CoverMap cover;
    cover.Build(lvl, nav);
    Json         cells = Json::Array();
    const glm::vec2 lo = nav.Lo(), hi = nav.Hi();
    size_t       count = 0;
    const size_t cap   = 250000;
    for (float z = lo.y + step * 0.5f; z < hi.y && count < cap; z += step) {
        for (float x = lo.x + step * 0.5f; x < hi.x && count < cap; x += step) {
            const glm::vec3 p{x, nav.Ground(), z};
            if (!nav.Walkable(p)) continue;
            Json c = Json::Array();
            c.Push(Json(x));
            c.Push(Json(nav.Ground()));
            c.Push(Json(z));
            cells.Push(std::move(c));
            ++count;
        }
    }
    Json pts = Json::Array();
    for (const CoverPoint& cp : cover.Points()) {
        Json j = Json::Object();
        j.Set("pos", WriteVec3(cp.pos));
        j.Set("wall", WriteVec3(cp.wall));
        j.Set("height", Json(cp.height));
        j.Set("low", Json(cp.low));
        pts.Push(std::move(j));
    }
    Json res = Json::Object();
    res.Set("ok", Json(true));
    res.Set("cell", Json(step));
    res.Set("cells", std::move(cells));
    res.Set("cover", std::move(pts));
    res.Set("truncated", Json(count >= cap));
    res.Set("ms", Json(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count()));
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandleGetOutgoing(const HttpRequest&) {
    std::vector<OutgoingChange> batch;
    {
        std::lock_guard<std::mutex> lock(outgoingMu_);
        batch.swap(outgoing_);
    }
    Json arr = Json::Array();
    for (const OutgoingChange& c : batch) {
        Json jc = Json::Object();
        jc.Set("guid", Json(c.guid));
        if (c.hasPos) jc.Set("pos", WriteVec3(c.pos));
        if (c.hasRot) jc.Set("rot", WriteQuat(c.rot));
        if (c.hasScale) jc.Set("scale", WriteVec3(c.scale));
        arr.Push(std::move(jc));
    }
    Json res = Json::Object();
    res.Set("ok", Json(true));
    res.Set("changes", std::move(arr));
    return HttpResponse::Json(res.Dump());
}

HttpResponse MapLiveEdit::HandlePostOutgoing(const HttpRequest& req) {
    Json        body;
    std::string err;
    if (!Json::Parse(req.body, body, &err) || !body.IsObject()) return HttpResponse::Error(400, "invalid JSON: " + err);
    OutgoingChange ch;
    ch.guid = body["guid"].Str();
    if (ch.guid.empty()) return HttpResponse::Error(400, "missing guid");
    if (body.Has("pos")) ch.hasPos = true, ch.pos = ReadVec3(body["pos"]);
    if (body.Has("rot")) ch.hasRot = true, ch.rot = ReadQuat(body["rot"]);
    if (body.Has("scale")) ch.hasScale = true, ch.scale = ReadVec3(body["scale"], {1.0f, 1.0f, 1.0f});
    PushOutgoing(ch);
    Json res = Json::Object();
    res.Set("ok", Json(true));
    return HttpResponse::Json(res.Dump());
}

}  // namespace loco

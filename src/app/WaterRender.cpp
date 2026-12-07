#include "app/WaterRender.h"

#include "app/GroundLayers.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <vector>

#include "core/Math.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/Material.h"
#include "engine/renderer/OceanSurface.h"
#include "engine/renderer/SceneRenderer.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/renderer/VertexArray.h"
#include "engine/resources/MaterialManager.h"
#include "physics/Water.h"
#include "world/Level.h"

namespace loco {

namespace {

struct Mesh {
    std::vector<float>    v;  // position, normal, uv
    std::vector<uint32_t> i;
    glm::vec3             lo{1e9f}, hi{-1e9f};
    uint32_t Vert(const glm::vec3& p, const glm::vec3& n) {
        v.insert(v.end(), {p.x, p.y, p.z, n.x, n.y, n.z, 0.0f, 0.0f});
        lo = glm::min(lo, p), hi = glm::max(hi, p);
        return static_cast<uint32_t>(v.size() / 8 - 1);
    }
};

std::shared_ptr<se::VertexArray> Upload(const Mesh& m) {
    auto vb = std::make_shared<se::VertexBuffer>(const_cast<float*>(m.v.data()), static_cast<uint32_t>(m.v.size() * sizeof(float)));
    vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
    auto ib = std::make_shared<se::IndexBuffer>(const_cast<uint32_t*>(m.i.data()), static_cast<uint32_t>(m.i.size()));
    auto va = std::make_shared<se::VertexArray>();
    va->AddVertexBuffer(vb);
    va->SetIndexBuffer(ib);
    va->SetLocalBounds(m.lo, m.hi);
    return va;
}

}  // namespace

struct WaterRender::Impl {
    std::shared_ptr<se::Material>             model;
    std::shared_ptr<se::TextureMaterial>      groundLook, waterLook;
    std::vector<std::shared_ptr<se::VertexArray>> grounds, waters;
    std::vector<std::shared_ptr<se::TextureMaterial>> groundLooks, waterLooks;  // each ground's and surface's
    std::shared_ptr<se::OceanSurface>             ocean;  // the sea's, when it has waves
};

WaterRender::WaterRender() : impl_(std::make_unique<Impl>()) {}
WaterRender::~WaterRender() = default;

bool WaterRender::Empty() const { return impl_->grounds.empty() && impl_->waters.empty(); }

void WaterRender::Init(const Level& L) {
    Impl& s = *impl_;
    {
        namespace fs = std::filesystem;
        const fs::path dir    = fs::current_path() / "assets" / "shaders" / "core";
        auto           shader = se::MaterialManager::GetShader("ModelShader", dir / "model.vert", dir / "model.frag");
        s.model               = shader ? se::MaterialManager::CreateMaterial(shader) : se::MaterialManager::GetDefaultMaterial();
    }
    // The looks: the same sand and sea as the archipelago's (IslandsRender).
    s.groundLook                   = std::make_shared<se::TextureMaterial>();
    s.groundLook->Shading          = se::TextureMaterial::kShadingTerrain;
    s.groundLook->RoughnessFactor  = 0.9f;
    s.groundLook->ShadingParams[0] = {0.66f, 0.60f, 0.47f, 1.0f};   // dry sand; noise scale
    s.groundLook->ShadingParams[1] = {0.40f, 0.35f, 0.26f, 0.45f};  // wet sand; up to 0.45 m
    s.groundLook->ShadingParams[2] = {0.21f, 0.23f, 0.095f, 1.5f};  // scrub from 1.5 m
    s.groundLook->ShadingParams[3] = {0.34f, 0.31f, 0.27f, 0.70f};  // rock where steep
    s.groundLook->ShadingParams[4] = {0.62f, 0.58f, 0.44f, 0.20f};  // the sea floor's sand; its share under sea grass
    s.groundLook->ShadingParams[5] = {0.07f, 0.10f, 0.04f, 1.0f};   // sea grass; caustics
    // The textured ground, where its textures are there (else the ground above, made from noise).
    UseGroundLayers(*s.groundLook, MakeWaterLabGround());
    s.waterLook                   = std::make_shared<se::TextureMaterial>();
    s.waterLook->Shading           = se::TextureMaterial::kShadingWater;
    s.waterLook->RoughnessFactor   = 0.05f;
    s.waterLook->ShadingParams[0]  = {0.38f, 0.065f, 0.048f, 0.06f};   // absorption /m (red goes first); scattering /m (clear coastal water)
    s.waterLook->ShadingParams[1]  = {0.08f, 0.37f, 0.39f, 0.45f};     // what it scatters (teal, as the photos in _assets/reference/water); refraction
    s.waterLook->ShadingParams[2]  = {0.06f, 14.0f, 1.0f, 1.0f};       // wave slope, longest wave m, speed, foam
    s.waterLook->ShadingParams[3]  = {0.85f, 0.35f, 0.30f, 0.025f};    // wind's way, chop, roughness close by
    // ---- The ground of each height map ----
    for (const LevelHeightfield& f : L.fields) {
        if (!f.heights || f.columns < 2 || f.rows < 2) continue;
        // A forest floor: its own layers, painted where the level says (the trail, the mud).
        std::shared_ptr<se::TextureMaterial> look = s.groundLook;
        if (f.look == "forest" || f.look == "terrain") {
            look                   = std::make_shared<se::TextureMaterial>();
            look->Shading          = se::TextureMaterial::kShadingTerrain;
            look->RoughnessFactor  = 0.9f;
            look->ShadingParams[0] = {0.20f, 0.16f, 0.11f, 1.0f};   // (no textures: soil)
            look->ShadingParams[1] = {0.14f, 0.11f, 0.08f, -1e3f};  // (never wet)
            look->ShadingParams[2] = {0.16f, 0.18f, 0.08f, 1e3f};
            look->ShadingParams[3] = {0.30f, 0.30f, 0.26f, 0.70f};  // rock where steep
            look->ShadingParams[4] = {0.20f, 0.16f, 0.11f, 0.0f};
            look->ShadingParams[5] = {0.0f, 0.0f, 0.0f, 0.0f};      // no caustics
            static const std::vector<uint8_t> none;
            const glm::vec4 rect{f.corner.x, f.corner.y, static_cast<float>(f.columns - 1) * f.spacing, static_cast<float>(f.rows - 1) * f.spacing};
            UseGroundLayers(*look, f.look == "forest" ? MakeForestGround(f.paint ? *f.paint : none, f.paintSize, rect) : MakeTerrainGround(f));
        }
        s.groundLooks.push_back(look);
        Mesh m;
        for (int j = 0; j < f.rows; ++j)
            for (int i = 0; i < f.columns; ++i) {
                const float     dx = (f.At(i + 1, j) - f.At(i - 1, j)) / (2.0f * f.spacing), dz = (f.At(i, j + 1) - f.At(i, j - 1)) / (2.0f * f.spacing);
                const glm::vec3 p{f.corner.x + static_cast<float>(i) * f.spacing, f.At(i, j), f.corner.y + static_cast<float>(j) * f.spacing};
                m.Vert(p, glm::normalize(glm::vec3(-dx, 1.0f, -dz)));
            }
        // (Split as Bullet splits each square: from (x, z+1) to (x+1, z); wound to face up.)
        for (int j = 0; j + 1 < f.rows; ++j)
            for (int i = 0; i + 1 < f.columns; ++i) {
                const uint32_t a = static_cast<uint32_t>(j * f.columns + i), b = a + 1, c = a + static_cast<uint32_t>(f.columns), d = c + 1;
                m.i.insert(m.i.end(), {a, c, b, b, c, d});
            }
        s.grounds.push_back(Upload(m));
    }
    // ---- Each water surface the level does not draw itself: from above, and from below ----
    for (const WaterVolume& w : L.water) {
        if (!w.drawn) continue;
        // A sea with waves: the engine's grid round the eye, moved by them (as Water feels them);
        // the shading's own short waves only the chop on them, blown the same way.
        // (LOCO_OCEAN=0: drawn flat as before, the waves felt but not drawn: what the render check
        // shows a floater out of step with.)
        const char* oceanEnv = std::getenv("LOCO_OCEAN");
        if (!w.waves.empty() && !s.ocean && !(oceanEnv && std::strcmp(oceanEnv, "0") == 0)) {
            s.ocean            = se::OceanSurface::Create(Swell(w));
            s.waterLook->Ocean = s.ocean;
            // The shading's short waves go on from the shortest drawn one down (Pierson-Moskowitz's
            // tail: each band 0.62 as long carries a slope of about 0.06 whatever its length).
            float shortest = 1e9f;
            for (const WaterWave& v : w.waves) shortest = std::min(shortest, v.length);
            s.waterLook->ShadingParams[2] = {0.06f, std::max(0.8f * shortest, 1.0f), 1.0f, 1.0f};
            // The wind's way: the waves' ways weighed by their energy (each is off it by its spread).
            glm::vec2 way{0.0f};
            for (const WaterWave& v : w.waves) way += v.height * v.height * glm::normalize(v.dir);
            way = glm::length(way) > 0.0f ? glm::normalize(way) : glm::vec2(1.0f, 0.0f);
            s.waterLook->ShadingParams[3].x = way.x, s.waterLook->ShadingParams[3].y = way.y;
            continue;
        }
        // Still water (a puddle, a pond): its own look, from its colour and how far one sees in it.
        // It takes on its tint going down and back up; what floats in it (silt) clouds it.
        std::shared_ptr<se::TextureMaterial> look = s.waterLook;
        if (w.waves.empty()) {
            look                   = std::make_shared<se::TextureMaterial>(*s.waterLook);
            look->Ocean            = nullptr;
            const glm::vec3 absorb = -2.0f * glm::log(glm::clamp(w.tint, glm::vec3(0.02f), glm::vec3(1.0f)));
            look->ShadingParams[0] = {absorb, 1.0f / std::max(w.clarity, 0.05f)};
            look->ShadingParams[1] = {0.35f * w.tint, 0.3f};
            look->ShadingParams[2] = {0.004f, 0.5f, 0.3f, 0.0f};   // hardly a ripple, no foam
            look->ShadingParams[3] = {1.0f, 0.0f, 0.0f, 0.015f};   // no chop: a mirror
        }
        // Still water in a hollow of a height map (a puddle): only where the ground is under it,
        // square by square of the map; from above alone.
        const LevelHeightfield* under = nullptr;
        for (const LevelHeightfield& f : L.fields)
            if (w.waves.empty() && f.heights && f.Covers(w.min.x, w.min.y) && f.Covers(w.max.x, w.max.y)) under = &f;
        if (under) {
            const LevelHeightfield& f = *under;
            Mesh                    m;
            const int i0 = static_cast<int>(std::floor((w.min.x - f.corner.x) / f.spacing)), i1 = static_cast<int>(std::ceil((w.max.x - f.corner.x) / f.spacing));
            const int j0 = static_cast<int>(std::floor((w.min.y - f.corner.y) / f.spacing)), j1 = static_cast<int>(std::ceil((w.max.y - f.corner.y) / f.spacing));
            for (int j = j0; j < j1; ++j)
                for (int i = i0; i < i1; ++i) {
                    const float low = std::min({f.At(i, j), f.At(i + 1, j), f.At(i, j + 1), f.At(i + 1, j + 1)});
                    if (low >= w.level) continue;
                    const float    x = f.corner.x + static_cast<float>(i) * f.spacing, z = f.corner.y + static_cast<float>(j) * f.spacing;
                    const uint32_t a = m.Vert({x, w.level, z}, {0.0f, 1.0f, 0.0f}), b = m.Vert({x + f.spacing, w.level, z}, {0.0f, 1.0f, 0.0f});
                    const uint32_t c = m.Vert({x, w.level, z + f.spacing}, {0.0f, 1.0f, 0.0f}), d = m.Vert({x + f.spacing, w.level, z + f.spacing}, {0.0f, 1.0f, 0.0f});
                    m.i.insert(m.i.end(), {a, c, b, b, c, d});
                }
            if (!m.i.empty()) s.waters.push_back(Upload(m)), s.waterLooks.push_back(look);
            continue;
        }
        const int n = 16;
        for (int side = 0; side < 2; ++side) {
            Mesh m;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    const float x = glm::mix(w.min.x, w.max.x, static_cast<float>(i) / n), z = glm::mix(w.min.y, w.max.y, static_cast<float>(j) / n);
                    m.Vert({x, w.level, z}, {0.0f, side == 0 ? 1.0f : -1.0f, 0.0f});
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    const uint32_t a = static_cast<uint32_t>(j * (n + 1) + i), b = a + 1, c = a + static_cast<uint32_t>(n + 1), d = c + 1;
                    if (side == 0) m.i.insert(m.i.end(), {a, c, b, b, c, d});
                    else m.i.insert(m.i.end(), {a, b, c, b, d, c});
                }
            s.waters.push_back(Upload(m));
            s.waterLooks.push_back(look);
        }
    }
}

void WaterRender::Shutdown() {
    impl_->grounds.clear(), impl_->waters.clear(), impl_->ocean.reset();
    impl_->groundLooks.clear(), impl_->waterLooks.clear();
    impl_->model.reset(), impl_->groundLook.reset(), impl_->waterLook.reset();
}

void WaterRender::SetWaterMap(uint32_t map, const glm::vec4& rect, uint32_t detail, float detailScale) {
    if (!impl_->waterLook) return;
    impl_->waterLook->ShadingMap = map, impl_->waterLook->ShadingMapRect = rect;
    impl_->waterLook->ShadingDetail = detail, impl_->waterLook->ShadingDetailScale = detailScale;
    for (const auto& look : impl_->waterLooks)
        look->ShadingMap = map, look->ShadingMapRect = rect, look->ShadingDetail = detail, look->ShadingDetailScale = detailScale;
}

void WaterRender::Frame(se::SceneRenderer& r) {
    Impl& s = *impl_;
    for (size_t i = 0; i < s.grounds.size(); ++i) r.Submit(s.grounds[i], s.model, glm::mat4(1.0f), true, true, 1.0f, s.groundLooks[i]);
    for (size_t i = 0; i < s.waters.size(); ++i) r.Submit(s.waters[i], s.model, glm::mat4(1.0f), false, true, 1.0f, s.waterLooks[i]);
    if (s.ocean) {
        const glm::mat4 at = s.ocean->Transform(r.GetCameraPosition());
        r.Submit(s.ocean->Top(), s.model, at, false, true, 1.0f, s.waterLook);
        r.Submit(s.ocean->Under(), s.model, at, false, true, 1.0f, s.waterLook);
    }
}

}  // namespace loco

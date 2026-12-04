#include "app/WaterRender.h"

#include "app/GroundLayers.h"

#include <filesystem>
#include <vector>

#include "core/Math.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/Material.h"
#include "engine/renderer/SceneRenderer.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/renderer/VertexArray.h"
#include "engine/resources/MaterialManager.h"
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
        }
    }
}

void WaterRender::Shutdown() {
    impl_->grounds.clear(), impl_->waters.clear();
    impl_->model.reset(), impl_->groundLook.reset(), impl_->waterLook.reset();
}

void WaterRender::SetWaterMap(uint32_t map, const glm::vec4& rect, uint32_t detail, float detailScale) {
    if (!impl_->waterLook) return;
    impl_->waterLook->ShadingMap = map, impl_->waterLook->ShadingMapRect = rect;
    impl_->waterLook->ShadingDetail = detail, impl_->waterLook->ShadingDetailScale = detailScale;
}

void WaterRender::Frame(se::SceneRenderer& r) {
    Impl& s = *impl_;
    for (const auto& g : s.grounds) r.Submit(g, s.model, glm::mat4(1.0f), true, true, 1.0f, s.groundLook);
    for (const auto& w : s.waters) r.Submit(w, s.model, glm::mat4(1.0f), false, true, 1.0f, s.waterLook);
}

}  // namespace loco

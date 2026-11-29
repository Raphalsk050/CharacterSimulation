#include "app/MeshBuilder.h"

#include "engine/renderer/Buffer.h"
#include "engine/renderer/VertexArray.h"

namespace loco {

void MeshBuilder::Vertex(const glm::vec3& p, const glm::vec3& n, const glm::vec2& uv) {
    vertices_.insert(vertices_.end(), {p.x, p.y, p.z, n.x, n.y, n.z, uv.x, uv.y});
}

void MeshBuilder::Quad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n, const glm::vec2& uvSize) {
    uint32_t base = static_cast<uint32_t>(VertexCount());
    Vertex(a, n, {0.0f, 0.0f});
    Vertex(b, n, {uvSize.x, 0.0f});
    Vertex(c, n, {uvSize.x, uvSize.y});
    Vertex(d, n, {0.0f, uvSize.y});
    indices_.insert(indices_.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}

void MeshBuilder::Box(const glm::vec3& c, const glm::vec3& h, float uvPerMetre) {
    auto uv = [&](float w, float t) { return uvPerMetre > 0.0f ? glm::vec2(w * 2.0f * uvPerMetre, t * 2.0f * uvPerMetre) : glm::vec2(1.0f); };
    const glm::vec3 x(h.x, 0, 0), y(0, h.y, 0), z(0, 0, h.z);
    // Counter-clockwise seen from outside.
    Quad(c + x - y + z, c + x - y - z, c + x + y - z, c + x + y + z, {1, 0, 0}, uv(h.z, h.y));
    Quad(c - x - y - z, c - x - y + z, c - x + y + z, c - x + y - z, {-1, 0, 0}, uv(h.z, h.y));
    Quad(c - x + y + z, c + x + y + z, c + x + y - z, c - x + y - z, {0, 1, 0}, uv(h.x, h.z));
    Quad(c - x - y - z, c + x - y - z, c + x - y + z, c - x - y + z, {0, -1, 0}, uv(h.x, h.z));
    Quad(c - x - y + z, c + x - y + z, c + x + y + z, c - x + y + z, {0, 0, 1}, uv(h.x, h.y));
    Quad(c + x - y - z, c - x - y - z, c - x + y - z, c + x + y - z, {0, 0, -1}, uv(h.x, h.y));
}

void MeshBuilder::Cylinder(const glm::vec3& c, float radius, float halfHeight, int segments) {
    for (int i = 0; i < segments; ++i) {
        float     a0 = kTwoPi * static_cast<float>(i) / static_cast<float>(segments);
        float     a1 = kTwoPi * static_cast<float>(i + 1) / static_cast<float>(segments);
        glm::vec3 n0(std::cos(a0), 0.0f, std::sin(a0)), n1(std::cos(a1), 0.0f, std::sin(a1));
        glm::vec3 b0 = c + n0 * radius - kUp * halfHeight, b1 = c + n1 * radius - kUp * halfHeight;
        glm::vec3 t0 = c + n0 * radius + kUp * halfHeight, t1 = c + n1 * radius + kUp * halfHeight;
        uint32_t  base = static_cast<uint32_t>(VertexCount());
        float     u0 = static_cast<float>(i) / segments, u1 = static_cast<float>(i + 1) / segments;
        // Smooth side (winding: counter-clockwise from outside).
        Vertex(b1, n1, {u1, 0.0f});
        Vertex(b0, n0, {u0, 0.0f});
        Vertex(t0, n0, {u0, 1.0f});
        Vertex(t1, n1, {u1, 1.0f});
        indices_.insert(indices_.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
        // Caps.
        base = static_cast<uint32_t>(VertexCount());
        Vertex(c + kUp * halfHeight, kUp, {0.5f, 0.5f});
        Vertex(t1, kUp, {u1, 1.0f});
        Vertex(t0, kUp, {u0, 1.0f});
        Vertex(c - kUp * halfHeight, -kUp, {0.5f, 0.5f});
        Vertex(b0, -kUp, {u0, 0.0f});
        Vertex(b1, -kUp, {u1, 0.0f});
        indices_.insert(indices_.end(), {base, base + 1, base + 2, base + 3, base + 4, base + 5});
    }
}

void MeshBuilder::Sphere(const glm::vec3& c, float radius, int segments, int rings) {
    uint32_t base = static_cast<uint32_t>(VertexCount());
    for (int r = 0; r <= rings; ++r) {
        float v   = static_cast<float>(r) / static_cast<float>(rings);
        float phi = kPi * v;
        for (int s = 0; s <= segments; ++s) {
            float     u     = static_cast<float>(s) / static_cast<float>(segments);
            float     theta = kTwoPi * u;
            glm::vec3 n(std::sin(phi) * std::cos(theta), std::cos(phi), std::sin(phi) * std::sin(theta));
            Vertex(c + n * radius, n, {u, v});
        }
    }
    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < segments; ++s) {
            uint32_t a = base + static_cast<uint32_t>(r * (segments + 1) + s), b = a + static_cast<uint32_t>(segments + 1);
            indices_.insert(indices_.end(), {a, a + 1, b, a + 1, b + 1, b});
        }
    }
}

void MeshBuilder::Transform(const Xform& x, size_t fromVertex) {
    for (size_t i = fromVertex; i < VertexCount(); ++i) {
        float*    v = &vertices_[i * 8];
        glm::vec3 p = x.Apply({v[0], v[1], v[2]});
        glm::vec3 n = x.rot * glm::vec3(v[3], v[4], v[5]);
        v[0] = p.x, v[1] = p.y, v[2] = p.z, v[3] = n.x, v[4] = n.y, v[5] = n.z;
    }
}

std::shared_ptr<se::VertexArray> MeshBuilder::Build() const {
    auto vb = std::make_shared<se::VertexBuffer>(vertices_.data(), static_cast<uint32_t>(vertices_.size() * sizeof(float)));
    vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
    auto ib = std::make_shared<se::IndexBuffer>(indices_.data(), static_cast<uint32_t>(indices_.size()));
    auto va = std::make_shared<se::VertexArray>();
    va->AddVertexBuffer(vb);
    va->SetIndexBuffer(ib);
    return va;
}

}  // namespace loco

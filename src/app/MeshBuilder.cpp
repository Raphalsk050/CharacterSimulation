#include "app/MeshBuilder.h"

#include <algorithm>
#include <cstdlib>

#include "engine/renderer/AutoLod.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/VertexArray.h"

namespace loco {

void MeshBuilder::Vertex(const glm::vec3& p, const glm::vec3& n, const glm::vec2& uv) {
    vertices_.insert(vertices_.end(), {p.x, p.y, p.z, n.x, n.y, n.z, uv.x, uv.y});
}

void MeshBuilder::Append(const float* positionsNormals, size_t vertexCount, const uint32_t* triangles, size_t indexCount) {
    const uint32_t base = static_cast<uint32_t>(VertexCount());
    for (size_t v = 0; v < vertexCount; ++v) {
        const float* p = positionsNormals + v * 6;
        Vertex({p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {0.0f, 0.0f});
    }
    for (size_t i = 0; i < indexCount; ++i) indices_.push_back(base + triangles[i]);
}

void MeshBuilder::AppendTextured(const float* positionsNormalsUvs, size_t vertexCount, const uint32_t* triangles, size_t indexCount) {
    const uint32_t base = static_cast<uint32_t>(VertexCount());
    vertices_.insert(vertices_.end(), positionsNormalsUvs, positionsNormalsUvs + vertexCount * 8);
    for (size_t i = 0; i < indexCount; ++i) indices_.push_back(base + triangles[i]);
}

void MeshBuilder::Quad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n, const glm::vec2& uvSize) {
    uint32_t base = static_cast<uint32_t>(VertexCount());
    Vertex(a, n, {0.0f, 0.0f});
    Vertex(b, n, {uvSize.x, 0.0f});
    Vertex(c, n, {uvSize.x, uvSize.y});
    Vertex(d, n, {0.0f, uvSize.y});
    indices_.insert(indices_.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}

void MeshBuilder::Box(const glm::vec3& c, const glm::vec3& h, float uvPerMetre, float bevel) {
    // With a bevel each face stops short of its edges, a strip at 45 degrees joins two faces along
    // each edge and a triangle closes each corner: an edge that catches the light, as real ones do.
    const float     e = std::clamp(bevel, 0.0f, 0.45f * std::min(h.x, std::min(h.y, h.z)));
    const glm::vec3 x(h.x, 0, 0), y(0, h.y, 0), z(0, 0, h.z);
    const glm::vec3 xi(h.x - e, 0, 0), yi(0, h.y - e, 0), zi(0, 0, h.z - e);  // a face's reach along the other two axes
    auto uv = [&](float w, float t) { return uvPerMetre > 0.0f ? glm::vec2((w - e) * 2.0f * uvPerMetre, (t - e) * 2.0f * uvPerMetre) : glm::vec2(1.0f); };
    // Counter-clockwise seen from outside.
    Quad(c + x - yi + zi, c + x - yi - zi, c + x + yi - zi, c + x + yi + zi, {1, 0, 0}, uv(h.z, h.y));
    Quad(c - x - yi - zi, c - x - yi + zi, c - x + yi + zi, c - x + yi - zi, {-1, 0, 0}, uv(h.z, h.y));
    Quad(c - xi + y + zi, c + xi + y + zi, c + xi + y - zi, c - xi + y - zi, {0, 1, 0}, uv(h.x, h.z));
    Quad(c - xi - y - zi, c + xi - y - zi, c + xi - y + zi, c - xi - y + zi, {0, -1, 0}, uv(h.x, h.z));
    Quad(c - xi - yi + z, c + xi - yi + z, c + xi + yi + z, c - xi + yi + z, {0, 0, 1}, uv(h.x, h.y));
    Quad(c + xi - yi - z, c - xi - yi - z, c - xi + yi - z, c + xi + yi - z, {0, 0, -1}, uv(h.x, h.y));
    if (e <= 0.0f) return;
    const glm::vec3 full[3] = {x, y, z}, inner[3] = {xi, yi, zi};
    for (int a = 0; a < 3; ++a) {  // the four edges along axis a
        const int b = (a + 1) % 3, d = (a + 2) % 3;
        for (float sb : {-1.0f, 1.0f}) {
            for (float sd : {-1.0f, 1.0f}) {
                const glm::vec3 onB = c + sb * full[b] + sd * inner[d], onD = c + sb * inner[b] + sd * full[d];  // the edge's line on each face
                const glm::vec3 n   = glm::normalize(sb * glm::normalize(full[b]) + sd * glm::normalize(full[d]));
                FlatQuad(onB - inner[a], onB + inner[a], onD + inner[a], onD - inner[a], n);
            }
        }
    }
    for (float sx : {-1.0f, 1.0f}) {
        for (float sy : {-1.0f, 1.0f}) {
            for (float sz : {-1.0f, 1.0f}) {
                const glm::vec3 n = glm::normalize(glm::vec3(sx, sy, sz));
                Tri(c + sx * x + sy * yi + sz * zi, n, c + sx * xi + sy * y + sz * zi, n, c + sx * xi + sy * yi + sz * z, n, n);
            }
        }
    }
}

void MeshBuilder::Cylinder(const glm::vec3& c, float radius, float halfHeight, int segments, float uvPerMetre) {
    // With a scale the pattern keeps its size: round the side by the arc, across the caps by x and z.
    const float around = uvPerMetre > 0.0f ? kTwoPi * radius * uvPerMetre : 1.0f, up = uvPerMetre > 0.0f ? 2.0f * halfHeight * uvPerMetre : 1.0f;
    auto        cap    = [&](const glm::vec3& p, float u, float v) { return uvPerMetre > 0.0f ? glm::vec2((p.x - c.x) * uvPerMetre, (p.z - c.z) * uvPerMetre) : glm::vec2(u, v); };
    for (int i = 0; i < segments; ++i) {
        float     a0 = kTwoPi * static_cast<float>(i) / static_cast<float>(segments);
        float     a1 = kTwoPi * static_cast<float>(i + 1) / static_cast<float>(segments);
        glm::vec3 n0(std::cos(a0), 0.0f, std::sin(a0)), n1(std::cos(a1), 0.0f, std::sin(a1));
        glm::vec3 b0 = c + n0 * radius - kUp * halfHeight, b1 = c + n1 * radius - kUp * halfHeight;
        glm::vec3 t0 = c + n0 * radius + kUp * halfHeight, t1 = c + n1 * radius + kUp * halfHeight;
        uint32_t  base = static_cast<uint32_t>(VertexCount());
        float     u0 = static_cast<float>(i) / segments, u1 = static_cast<float>(i + 1) / segments;
        // Smooth side (winding: counter-clockwise from outside).
        Vertex(b1, n1, {u1 * around, 0.0f});
        Vertex(b0, n0, {u0 * around, 0.0f});
        Vertex(t0, n0, {u0 * around, up});
        Vertex(t1, n1, {u1 * around, up});
        indices_.insert(indices_.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
        // Caps.
        base = static_cast<uint32_t>(VertexCount());
        Vertex(c + kUp * halfHeight, kUp, cap(c, 0.5f, 0.5f));
        Vertex(t1, kUp, cap(t1, u1, 1.0f));
        Vertex(t0, kUp, cap(t0, u0, 1.0f));
        Vertex(c - kUp * halfHeight, -kUp, cap(c, 0.5f, 0.5f));
        Vertex(b0, -kUp, cap(b0, u0, 0.0f));
        Vertex(b1, -kUp, cap(b1, u1, 0.0f));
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

void MeshBuilder::Tri(const glm::vec3& a, const glm::vec3& na, const glm::vec3& b, const glm::vec3& nb, const glm::vec3& c, const glm::vec3& nc, const glm::vec3& facing) {
    const glm::vec3 n = glm::cross(b - a, c - a);
    if (glm::dot(n, n) < 1e-18f) return;  // nothing to draw
    uint32_t base = static_cast<uint32_t>(VertexCount());
    Vertex(a, na, {0.0f, 0.0f});
    if (glm::dot(n, facing) >= 0.0f) {
        Vertex(b, nb, {1.0f, 0.0f});
        Vertex(c, nc, {1.0f, 1.0f});
    } else {
        Vertex(c, nc, {1.0f, 1.0f});
        Vertex(b, nb, {1.0f, 0.0f});
    }
    indices_.insert(indices_.end(), {base, base + 1, base + 2});
}

void MeshBuilder::FlatQuad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n) {
    Tri(a, n, b, n, c, n, n);
    Tri(a, n, c, n, d, n, n);
}

namespace {

float Cross2(const glm::vec2& a, const glm::vec2& b) { return a.x * b.y - a.y * b.x; }

bool InTriangle(const glm::vec2& p, const glm::vec2& a, const glm::vec2& b, const glm::vec2& c) {
    const float d1 = Cross2(b - a, p - a), d2 = Cross2(c - b, p - b), d3 = Cross2(a - c, p - c);
    return d1 >= 0.0f && d2 >= 0.0f && d3 >= 0.0f;
}

// Triangles of a simple counter-clockwise polygon (ear clipping).
std::vector<int> EarClip(const std::vector<glm::vec2>& p) {
    std::vector<int> idx(p.size()), out;
    for (size_t i = 0; i < p.size(); ++i) idx[i] = static_cast<int>(i);
    while (idx.size() > 3) {
        const size_t m     = idx.size();
        bool         found = false;
        for (size_t i = 0; i < m; ++i) {
            const int   a = idx[(i + m - 1) % m], b = idx[i], c = idx[(i + 1) % m];
            const float turn = Cross2(p[b] - p[a], p[c] - p[b]);
            if (std::abs(turn) < 1e-12f) {  // a point on a straight edge: it changes nothing
                idx.erase(idx.begin() + static_cast<long>(i));
                found = true;
                break;
            }
            if (turn < 0.0f) continue;  // reflex
            bool inside = false;
            for (int j : idx) {
                if (j != a && j != b && j != c && InTriangle(p[j], p[a], p[b], p[c])) {
                    inside = true;
                    break;
                }
            }
            if (inside) continue;
            out.insert(out.end(), {a, b, c});
            idx.erase(idx.begin() + static_cast<long>(i));
            found = true;
            break;
        }
        if (!found) break;  // not simple: what is left is dropped
    }
    if (idx.size() == 3) out.insert(out.end(), {idx[0], idx[1], idx[2]});
    return out;
}

}  // namespace

void MeshBuilder::Extrude(const std::vector<glm::vec2>& outline, float x, float hw, float chamfer) {
    if (outline.size() < 3) return;
    std::vector<glm::vec2> p = outline;  // (z, y)
    float                  area = 0.0f;
    for (size_t i = 0; i < p.size(); ++i) area += Cross2(p[i], p[(i + 1) % p.size()]);
    if (area < 0.0f) std::reverse(p.begin(), p.end());
    const size_t n = p.size();
    const float  c = std::clamp(chamfer, 0.0f, hw * 0.9f);
    // The outline drawn in by the bevel (mitred corners).
    std::vector<glm::vec2> q(n);
    for (size_t i = 0; i < n; ++i) {
        const glm::vec2 e0 = p[i] - p[(i + n - 1) % n], e1 = p[(i + 1) % n] - p[i];
        const glm::vec2 n0 = glm::normalize(glm::vec2(-e0.y, e0.x)), n1 = glm::normalize(glm::vec2(-e1.y, e1.x));
        glm::vec2       mid = n0 + n1;
        mid                 = glm::length(mid) > 1e-4f ? glm::normalize(mid) : n0;
        q[i]                = p[i] + mid * (c / std::max(glm::dot(mid, n0), 0.35f));
    }
    auto at = [&](const glm::vec2& v, float px) { return glm::vec3(px, v.y, v.x); };
    const float inner = x + hw - c, innerB = x - hw + c;
    for (size_t i = 0; i < n; ++i) {
        const size_t    j  = (i + 1) % n;
        const glm::vec2 e  = p[j] - p[i];
        if (glm::length(e) < 1e-7f) continue;
        const glm::vec3 side = glm::normalize(glm::vec3(0.0f, -e.x, e.y));  // out of the outline
        FlatQuad(at(p[i], innerB), at(p[j], innerB), at(p[j], inner), at(p[i], inner), side);
        if (c > 0.0f) {
            const glm::vec3 up = glm::normalize(side + glm::vec3(1.0f, 0.0f, 0.0f)), down = glm::normalize(side - glm::vec3(1.0f, 0.0f, 0.0f));
            FlatQuad(at(p[i], inner), at(p[j], inner), at(q[j], x + hw), at(q[i], x + hw), up);
            FlatQuad(at(p[i], innerB), at(p[j], innerB), at(q[j], x - hw), at(q[i], x - hw), down);
        }
    }
    const std::vector<glm::vec2>& cap  = c > 0.0f ? q : p;
    const std::vector<int>        tris = EarClip(cap);
    const glm::vec3               px(1.0f, 0.0f, 0.0f), nx(-1.0f, 0.0f, 0.0f);
    for (size_t t = 0; t + 2 < tris.size(); t += 3) {
        const glm::vec2 &a = cap[static_cast<size_t>(tris[t])], &b = cap[static_cast<size_t>(tris[t + 1])], &d = cap[static_cast<size_t>(tris[t + 2])];
        Tri(at(a, x + hw), px, at(b, x + hw), px, at(d, x + hw), px, px);
        Tri(at(a, x - hw), nx, at(b, x - hw), nx, at(d, x - hw), nx, nx);
    }
}

void MeshBuilder::TubeZ(float x, float y, float z0, float z1, float r0, float r1, int segments, float chamfer) {
    if (z1 <= z0 || segments < 3) return;
    const float     c     = std::clamp(chamfer, 0.0f, std::min(std::min(r0, r1) * 0.5f, (z1 - z0) * 0.45f));
    const float     slope = (r1 - r0) / (z1 - z0);
    auto            radius = [&](float z) { return r0 + slope * (z - z0); };
    const glm::vec3 axis0(x, y, z0), axis1(x, y, z1);
    const float     za = z0 + c, zb = z1 - c;
    for (int i = 0; i < segments; ++i) {
        const float     a0 = kTwoPi * static_cast<float>(i) / static_cast<float>(segments), a1 = kTwoPi * static_cast<float>(i + 1) / static_cast<float>(segments);
        const glm::vec3 d0(std::cos(a0), std::sin(a0), 0.0f), d1(std::cos(a1), std::sin(a1), 0.0f);
        const glm::vec3 n0 = glm::normalize(d0 - glm::vec3(0.0f, 0.0f, slope)), n1 = glm::normalize(d1 - glm::vec3(0.0f, 0.0f, slope));
        const glm::vec3 b0 = glm::vec3(x, y, za) + d0 * radius(za), b1 = glm::vec3(x, y, za) + d1 * radius(za);
        const glm::vec3 t0 = glm::vec3(x, y, zb) + d0 * radius(zb), t1 = glm::vec3(x, y, zb) + d1 * radius(zb);
        const glm::vec3 face = glm::normalize(n0 + n1);
        Tri(b0, n0, b1, n1, t1, n1, face);
        Tri(b0, n0, t1, n1, t0, n0, face);
        // Bevelled rims.
        const float     ra = radius(z0) - c, rb = radius(z1) - c;
        const glm::vec3 e0 = axis0 + d0 * ra, e1 = axis0 + d1 * ra, f0 = axis1 + d0 * rb, f1 = axis1 + d1 * rb;
        if (c > 0.0f) {
            const glm::vec3 m0 = glm::normalize(d0 - glm::vec3(0, 0, 1)), m1 = glm::normalize(d1 - glm::vec3(0, 0, 1));
            const glm::vec3 k0 = glm::normalize(d0 + glm::vec3(0, 0, 1)), k1 = glm::normalize(d1 + glm::vec3(0, 0, 1));
            Tri(e0, m0, e1, m1, b1, m1, glm::normalize(m0 + m1));
            Tri(e0, m0, b1, m1, b0, m0, glm::normalize(m0 + m1));
            Tri(t0, k0, t1, k1, f1, k1, glm::normalize(k0 + k1));
            Tri(t0, k0, f1, k1, f0, k0, glm::normalize(k0 + k1));
        }
        // Ends.
        const glm::vec3 back(0, 0, -1), front(0, 0, 1);
        Tri(axis0, back, c > 0.0f ? e0 : b0, back, c > 0.0f ? e1 : b1, back, back);
        Tri(axis1, front, c > 0.0f ? f0 : t0, front, c > 0.0f ? f1 : t1, front, front);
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

void MeshBuilder::LightUv(size_t fromVertex, size_t fromIndex, const std::function<glm::vec2(const glm::vec3&, const glm::vec3&, const glm::vec3&)>& uvOf) {
    lightUv_.resize(VertexCount() * 2, -1.0f);
    for (size_t t = fromIndex; t + 2 < indices_.size(); t += 3) {
        glm::vec3 p[3];
        for (int k = 0; k < 3; ++k) {
            const float* v = &vertices_[static_cast<size_t>(indices_[t + static_cast<size_t>(k)]) * 8];
            p[k]           = {v[0], v[1], v[2]};
        }
        const glm::vec3 cross = glm::cross(p[1] - p[0], p[2] - p[0]);
        if (glm::dot(cross, cross) < 1e-20f) continue;
        const glm::vec3 normal = glm::normalize(cross), middle = (p[0] + p[1] + p[2]) / 3.0f;
        for (int k = 0; k < 3; ++k) {
            const size_t i = indices_[t + static_cast<size_t>(k)];
            if (i < fromVertex) continue;
            const glm::vec2 uv = uvOf(p[k], normal, middle);
            lightUv_[i * 2] = uv.x, lightUv_[i * 2 + 1] = uv.y;
        }
    }
}
std::shared_ptr<se::VertexArray> MeshBuilder::Build() const {
    std::shared_ptr<se::VertexBuffer> vb;
    if (lightUv_.empty()) {
        vb = std::make_shared<se::VertexBuffer>(vertices_.data(), static_cast<uint32_t>(vertices_.size() * sizeof(float)));
        vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
    } else {
        // Position, normal, uv; a tangent and a bitangent of no length (the shader then works the
        // texture's lie out for itself, as it does for a mesh without them); the lightmap's uv.
        const size_t       count = VertexCount();
        std::vector<float> wide(count * 16, 0.0f);
        for (size_t i = 0; i < count; ++i) {
            std::copy(vertices_.begin() + static_cast<std::ptrdiff_t>(i * 8), vertices_.begin() + static_cast<std::ptrdiff_t>(i * 8 + 8), wide.begin() + static_cast<std::ptrdiff_t>(i * 16));
            wide[i * 16 + 14] = i * 2 + 1 < lightUv_.size() ? lightUv_[i * 2] : -1.0f;
            wide[i * 16 + 15] = i * 2 + 1 < lightUv_.size() ? lightUv_[i * 2 + 1] : -1.0f;
        }
        vb = std::make_shared<se::VertexBuffer>(wide.data(), static_cast<uint32_t>(wide.size() * sizeof(float)));
        vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"},
                                        {se::ShaderDataType::Float3, "a_Tangent"}, {se::ShaderDataType::Float3, "a_Bitangent"}, {se::ShaderDataType::Float2, "a_LightUV"}}));
    }
    auto ib = std::make_shared<se::IndexBuffer>(indices_.data(), static_cast<uint32_t>(indices_.size()));
    auto va = std::make_shared<se::VertexArray>();
    va->AddVertexBuffer(vb);
    va->SetIndexBuffer(ib);
    // The box the positions lie in (8 floats a vertex, the position first): what it is culled by.
    if (vertices_.size() >= 8) {
        glm::vec3 lo(vertices_[0], vertices_[1], vertices_[2]), hi = lo;
        for (size_t i = 0; i + 2 < vertices_.size(); i += 8) {
            const glm::vec3 q(vertices_[i], vertices_[i + 1], vertices_[i + 2]);
            lo = glm::min(lo, q), hi = glm::max(hi, q);
        }
        va->SetLocalBounds(lo, hi);
    }
    // Its coarser levels (engine AutoLod): the render system draws the one its distance needs.
    // LOCO_LOD=0: none, here or on the characters.
    static const bool lodOff = [] {
        const char* e = std::getenv("LOCO_LOD");
        const bool  off = e && e[0] == '0';
        if (off) se::AutoLod::SetEnabled(false);
        return off;
    }();
    if (!lodOff && !vertices_.empty()) {
        se::AutoLod::Attach(va, vertices_.data(), VertexCount(), 8 * sizeof(float), indices_.data(), indices_.size(), vertices_.data() + 3, 8 * sizeof(float));
    }
    return va;
}

}  // namespace loco

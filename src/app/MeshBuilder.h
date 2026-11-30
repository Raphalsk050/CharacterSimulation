#pragma once
/**
 * MeshBuilder - Builds engine vertex arrays (position, normal, uv) from code. The level and the
 * props are all boxes, cylinders and spheres, so nothing in this project needs a model file
 * besides the character.
 */

#include <cstdint>
#include <memory>
#include <vector>

#include "core/Math.h"

namespace se {
class VertexArray;
}

namespace loco {

class MeshBuilder {
   public:
    // uvPerMetre > 0 maps the texture in world units (1 tile every 1/uvPerMetre metres) so a
    // grid texture has the same scale on every surface; 0 maps each face 0..1.
    // bevel: metres cut off each edge at 45 degrees (0: sharp).
    void Box(const glm::vec3& center, const glm::vec3& half, float uvPerMetre = 0.0f, float bevel = 0.0f);
    // axis = Y. uvPerMetre > 0: the texture keeps its size on the side and across the caps.
    void Cylinder(const glm::vec3& center, float radius, float halfHeight, int segments = 20, float uvPerMetre = 0.0f);
    void Sphere(const glm::vec3& center, float radius, int segments = 20, int rings = 12);
    // A side outline in (z, y) (any winding, concave allowed, no holes) extruded across x from
    // x - halfWidth to x + halfWidth, every edge bevelled by `chamfer`. Flat shaded.
    void Extrude(const std::vector<glm::vec2>& outline, float x, float halfWidth, float chamfer);
    // A tube along z about the line (x, y): radius r0 at z0, r1 at z1, both ends closed, their rims
    // bevelled by `chamfer`. Smooth round, flat ends.
    void TubeZ(float x, float y, float z0, float z1, float r0, float r1, int segments, float chamfer);
    // A mesh made elsewhere, as it is: vertexCount x (position, normal) and its triangles.
    void Append(const float* positionsNormals, size_t vertexCount, const uint32_t* triangles, size_t indexCount);
    void Transform(const Xform& x, size_t fromVertex = 0);  // moves everything appended so far
    size_t VertexCount() const { return vertices_.size() / 8; }

    std::shared_ptr<se::VertexArray> Build() const;
    bool                             Empty() const { return indices_.empty(); }

   private:
    void Vertex(const glm::vec3& p, const glm::vec3& n, const glm::vec2& uv);
    void Quad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n, const glm::vec2& uvSize);
    // A triangle facing `facing` (its winding is put right), each corner with its own normal.
    void Tri(const glm::vec3& a, const glm::vec3& na, const glm::vec3& b, const glm::vec3& nb, const glm::vec3& c, const glm::vec3& nc, const glm::vec3& facing);
    void FlatQuad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n);

    std::vector<float>    vertices_;
    std::vector<uint32_t> indices_;
};

}  // namespace loco

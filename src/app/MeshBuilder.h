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
    void Box(const glm::vec3& center, const glm::vec3& half, float uvPerMetre = 0.0f);
    void Cylinder(const glm::vec3& center, float radius, float halfHeight, int segments = 20);  // axis = Y
    void Sphere(const glm::vec3& center, float radius, int segments = 20, int rings = 12);
    void Transform(const Xform& x, size_t fromVertex = 0);  // moves everything appended so far
    size_t VertexCount() const { return vertices_.size() / 8; }

    std::shared_ptr<se::VertexArray> Build() const;
    bool                             Empty() const { return indices_.empty(); }

   private:
    void Vertex(const glm::vec3& p, const glm::vec3& n, const glm::vec2& uv);
    void Quad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n, const glm::vec2& uvSize);

    std::vector<float>    vertices_;
    std::vector<uint32_t> indices_;
};

}  // namespace loco

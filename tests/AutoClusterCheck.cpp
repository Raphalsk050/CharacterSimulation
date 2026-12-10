// loco_tests autoclusters: every static mesh made cluster geometry by itself (se::AutoClusters), on
// a GL context of its own in a window that is never shown. What is made and what is refused, and
// why: a static mesh is made (its buffers' copies let go), a lightmapped one too; one whose
// vertices change, one laid out otherwise, one without indices, one too small, one first drawn as
// glass, and a coarser level of another are not. A copy drawn as glass is drawn as before. A mesh
// whose VertexArray goes is taken out of the renderer, the others keep what they are; a renderer
// cleared under a mesh leaves it drawn as before. Each look a mesh is placed with is a list of its
// own, culled by a sphere round its copies.
#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <glm.hpp>
#include <gtc/matrix_transform.hpp>

#include "engine/Log.h"
#include "engine/Shader.h"
#include "engine/renderer/AutoClusters.h"
#include "engine/renderer/AutoLod.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/ClusterRenderer.h"
#include "engine/renderer/Material.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/renderer/VertexArray.h"

namespace {

int failures = 0;

void Check(bool ok, const std::string& what) {
    std::printf("##   %-4s %s\n", ok ? "ok" : "FAIL", what.c_str());
    if (!ok) ++failures;
}

// A wavy sheet of n x n squares (2 n^2 triangles), `wide` floats a vertex: 8 (position, normal,
// uv) or 16 (and a tangent, a bitangent and a lightmap uv, as MeshBuilder lays out lightmapped meshes).
struct Sheet {
    std::vector<float>    v;
    std::vector<uint32_t> i;
};
Sheet MakeSheet(int n, int wide, float x0 = 0.0f) {
    Sheet s;
    for (int y = 0; y <= n; ++y)
        for (int x = 0; x <= n; ++x) {
            const float u = static_cast<float>(x) / n, w = static_cast<float>(y) / n;
            const float h = 0.15f * std::sin(u * 9.0f) * std::cos(w * 7.0f);
            const float row[16] = {x0 + u * 4.0f, h, w * 4.0f, 0.0f, 1.0f, 0.0f, u, w, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, u * 0.5f, w * 0.5f};
            s.v.insert(s.v.end(), row, row + wide);
        }
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            const uint32_t a = static_cast<uint32_t>(y * (n + 1) + x), b = a + 1, c = a + static_cast<uint32_t>(n + 1), d = c + 1;
            s.i.insert(s.i.end(), {a, c, b, b, c, d});
        }
    return s;
}

se::BufferLayout Narrow() { return se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}); }
se::BufferLayout Wide() {
    return se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"},
                             {se::ShaderDataType::Float3, "a_Tangent"}, {se::ShaderDataType::Float3, "a_Bitangent"}, {se::ShaderDataType::Float2, "a_LightUV"}});
}

enum class Kind { Static, Lightmapped, Dynamic, OddLayout, NoIndices };

std::shared_ptr<se::VertexArray> MakeMesh(int n, Kind kind, float x0 = 0.0f) {
    const Sheet s  = MakeSheet(n, kind == Kind::Lightmapped ? 16 : 8, x0);
    const auto  sz = static_cast<uint32_t>(s.v.size() * sizeof(float));
    std::shared_ptr<se::VertexBuffer> vb;
    if (kind == Kind::Dynamic) {
        vb = std::make_shared<se::VertexBuffer>(sz);
        vb->SetLayout(Narrow());
        vb->SetData(s.v.data(), sz);
    } else {
        vb = std::make_shared<se::VertexBuffer>(s.v.data(), sz);
        if (kind == Kind::OddLayout) vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float4, "a_Position"}, {se::ShaderDataType::Float4, "a_Normal"}}));
        else vb->SetLayout(kind == Kind::Lightmapped ? Wide() : Narrow());
    }
    auto va = std::make_shared<se::VertexArray>();
    va->AddVertexBuffer(vb);
    if (kind != Kind::NoIndices) va->SetIndexBuffer(std::make_shared<se::IndexBuffer>(s.i.data(), static_cast<uint32_t>(s.i.size())));
    va->SetLocalBounds(glm::vec3(x0, -0.2f, 0.0f), glm::vec3(x0 + 4.0f, 0.2f, 4.0f));
    return va;
}

const char* kReadsVs = R"(#version 430 core
layout(location = 0) in vec3 a_Position;
uniform int uClusters;
void main() { gl_Position = vec4(a_Position * float(1 + uClusters), 1.0); })";
const char* kPlainVs = R"(#version 430 core
layout(location = 0) in vec3 a_Position;
void main() { gl_Position = vec4(a_Position, 1.0); })";
const char* kFs = R"(#version 430 core
out vec4 o;
void main() { o = vec4(1.0); })";

using State = se::VertexArray::ClusterSlot::State;

}  // namespace

int RunAutoClusterCheck(int /*argc*/, char** /*argv*/) {
    se::LogInit(false);
    if (!glfwInit()) {
        std::printf("## autoclusters: no GLFW\n");
        return 1;
    }
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_FOCUS_ON_SHOW, GLFW_FALSE);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 5);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* window = glfwCreateWindow(64, 64, "loco_tests autoclusters", nullptr, nullptr);
    if (!window) {
        std::printf("## autoclusters: no GL context\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress));
    if (!se::AutoClusters::Enabled()) {
        std::printf("## autoclusters: off (SE_AUTO_CLUSTERS=0 or SE_CLUSTERS=0): nothing to check\n");
        glfwDestroyWindow(window), glfwTerminate();
        return 0;
    }
    {
        auto reads = std::make_shared<se::Material>(std::make_shared<se::Shader>(kReadsVs, kFs));
        auto plain = std::make_shared<se::Material>(std::make_shared<se::Shader>(kPlainVs, kFs));
        auto red   = std::make_shared<se::TextureMaterial>();
        auto blue  = std::make_shared<se::TextureMaterial>();
        auto glass = std::make_shared<se::TextureMaterial>();
        red->BaseColor = glm::vec4(1, 0, 0, 1), blue->BaseColor = glm::vec4(0, 0, 1, 1), glass->Glass = 0.6f;
        se::ClusterRenderer::Look look{reads, red};
        se::ClusterRenderer::Look lookBlue{reads, blue};
        se::ClusterRenderer::Look lookGlass{reads, glass};
        se::ClusterRenderer::Look lookPlain{plain, red};

        se::ClusterRenderer cr;
        se::AutoClusters    ac;
        const glm::mat4     at(1.0f);

        std::printf("## --- autoclusters_made: a static mesh of 2048 triangles\n");
        auto sheet = MakeMesh(32, Kind::Static);
        Check(sheet->GetVertexBuffers()[0]->CpuCopy() && sheet->GetIndexBuffer()->CpuCopy(), "its buffers keep a copy of what they were made with");
        Check(!ac.Place(cr, sheet, look, at, true), "first seen: drawn as it is while it is built");
        Check(sheet->Cluster().state == State::kBuilding, "... and it is being built");
        ac.Finish(cr);
        Check(sheet->Cluster().state == State::kReady && sheet->Cluster().mesh >= 0, "built: ready, with a number in the renderer");
        Check(cr.Meshes() == 1 && ac.Stats().Ready == 1, "the renderer holds one mesh");
        Check(!sheet->GetVertexBuffers()[0]->CpuCopy() && !sheet->GetIndexBuffer()->CpuCopy(), "the copies of its buffers let go");
        cr.BeginScene();
        Check(ac.Place(cr, sheet, look, at, true) && cr.Copies() == 1, "then placed as cluster geometry (one copy)");
        Check(!ac.Place(cr, sheet, lookGlass, at, true) && cr.Copies() == 1, "a copy drawn as glass: drawn as it is");
        Check(!ac.Place(cr, sheet, lookPlain, at, true), "a copy whose shader does not read cluster_fetch.glsl: drawn as it is");
        Check(se::AutoClusters::Wanted(*sheet), "the render system draws the whole mesh (not a coarser level)");

        std::printf("## --- autoclusters_looks: a list a look, culled round its copies\n");
        cr.BeginScene();
        ac.Place(cr, sheet, look, glm::translate(glm::mat4(1.0f), glm::vec3(-50, 0, 0)), true);
        ac.Place(cr, sheet, look, glm::translate(glm::mat4(1.0f), glm::vec3(50, 0, 0)), true);
        ac.Place(cr, sheet, lookBlue, at, true);
        Check(cr.Lists().size() == 2, "two looks, two lists (" + std::to_string(cr.Lists().size()) + ")");
        bool spread = false, tight = false;
        for (int l : cr.Lists()) {
            const glm::vec4 s = cr.ListSphere(l);
            if (cr.GetBucket(l).Look == red) spread = s.w > 50.0f && std::abs(s.x - 2.0f) < 1.0f;
            if (cr.GetBucket(l).Look == blue) tight = s.w < 5.0f && glm::distance(glm::vec3(s), glm::vec3(2, 0, 2)) < 1.0f;
        }
        Check(spread, "the red list's sphere holds both its copies, 100 m apart");
        Check(tight, "the blue list's sphere is round its one copy");

        std::printf("## --- autoclusters_lightmapped: a mesh with a lightmap's uv\n");
        auto lit = MakeMesh(16, Kind::Lightmapped, 10.0f);
        const size_t before = cr.Vertices();
        ac.Place(cr, lit, look, at, true);
        ac.Finish(cr);
        Check(lit->Cluster().state == State::kReady, "made (its lightmap's uv go with it)");
        Check(cr.Vertices() - before == 17u * 17u, "all of its vertices in the renderer (" + std::to_string(cr.Vertices() - before) + " of 289)");

        std::printf("## --- autoclusters_refused: what is never made, and why\n");
        auto expectRefused = [&](const std::shared_ptr<se::VertexArray>& va, se::AutoClusterStats::Reason why, const se::ClusterRenderer::Look& l, const char* what) {
            const uint32_t n = ac.Stats().RefusedBy[why];
            const bool     placed = ac.Place(cr, va, l, at, true);
            ac.Finish(cr);
            Check(!placed && va->Cluster().state == State::kRefused && ac.Stats().RefusedBy[why] == n + 1,
                  std::string(what) + ": refused, " + se::AutoClusterStats::ReasonName(why));
            Check(!se::AutoClusters::Wanted(*va), std::string(what) + ": its coarser levels drawn as before");
        };
        auto dynamic = MakeMesh(16, Kind::Dynamic);
        Check(dynamic->GetVertexBuffers()[0]->IsDynamic() && !dynamic->GetVertexBuffers()[0]->CpuCopy(), "a buffer given new data: dynamic, no copy kept");
        expectRefused(dynamic, se::AutoClusterStats::kDynamic, look, "vertices that change");
        expectRefused(MakeMesh(16, Kind::OddLayout), se::AutoClusterStats::kLayout, look, "a layout model.vert does not read");
        expectRefused(MakeMesh(16, Kind::NoIndices), se::AutoClusterStats::kNoIndices, look, "no indices");
        expectRefused(MakeMesh(16, Kind::Static), se::AutoClusterStats::kLook, lookGlass, "first drawn as glass");
        const uint32_t minimum = se::AutoClusters::MinTriangles();
        se::AutoClusters::MinTriangles() = 1000;
        expectRefused(MakeMesh(16, Kind::Static), se::AutoClusterStats::kSmall, look, "512 triangles, 1000 the fewest");
        se::AutoClusters::MinTriangles() = minimum;
        {
            const Sheet s     = MakeSheet(40, 8);
            auto        whole = MakeMesh(40, Kind::Static);
            const int   made  = se::AutoLod::Attach(whole, s.v.data(), s.v.size() / 8, 8 * sizeof(float), s.i.data(), s.i.size(), s.v.data() + 3, 8 * sizeof(float));
            Check(made > 0, "AutoLod made " + std::to_string(made) + " coarser levels of a sheet of 3200 triangles");
            bool levelsRefused = made > 0;
            for (const auto& l : whole->Lods()) levelsRefused = levelsRefused && !se::AutoClusters::Wanted(*l) && !l->GetIndexBuffer()->CpuCopy();
            Check(levelsRefused, "its coarser levels are never made (no copy of their indices kept)");
            Check(se::AutoClusters::Wanted(*whole), "the whole mesh is");
        }

        std::printf("## --- autoclusters_gone: a mesh whose VertexArray goes\n");
        auto a = MakeMesh(24, Kind::Static, 20.0f), b = MakeMesh(24, Kind::Static, 30.0f), c = MakeMesh(24, Kind::Static, 40.0f);
        for (auto* m : {&a, &b, &c}) ac.Place(cr, *m, look, at, true);
        ac.Finish(cr);
        const glm::mat4 view = glm::lookAt(glm::vec3(30, 6, -8), glm::vec3(30, 0, 2), glm::vec3(0, 1, 0));
        const glm::mat4 proj = glm::perspective(glm::radians(60.0f), 16.0f / 9.0f, 0.1f, 500.0f);
        auto            cut  = [&] {
            cr.BeginScene();
            ac.Place(cr, a, look, at, true), ac.Place(cr, c, look, at, true);
            return cr.CpuSelect(view, proj, 1080.0f);
        };
        const auto   seen   = cut();
        const size_t meshes = cr.Meshes();
        const int    idC    = c->Cluster().mesh;
        b.reset();
        ac.Update(cr);
        Check(cr.Meshes() == meshes - 1, "taken out of the renderer at the next frame (" + std::to_string(cr.Meshes()) + " meshes)");
        const auto after = cut();
        Check(seen.first > 0 && after == seen, "the others keep their numbers and draw the same clusters (" + std::to_string(after.first) + " clusters, " +
                                                   std::to_string(after.second) + " triangles)");
        Check(c->Cluster().mesh == idC, "... under the same numbers");

        std::printf("## --- autoclusters_cleared: the renderer cleared under a mesh\n");
        cr.Clear();
        auto d = MakeMesh(24, Kind::Static, 50.0f);
        ac.Place(cr, d, look, at, true);
        ac.Finish(cr);
        Check(d->Cluster().state == State::kReady && cr.Meshes() == 1, "a mesh made after it: ready, alone in the renderer");
        const int oldA = a->Cluster().mesh;
        a.reset();  // (its number, from before the clear, may be the new mesh's)
        ac.Update(cr);
        Check(cr.Meshes() == 1 && d->Cluster().mesh >= 0, "a mesh made before it going takes out nothing of the new renderer (its old number " + std::to_string(oldA) + ")");
        cr.BeginScene();
        Check(!ac.Place(cr, c, look, at, true) && cr.Copies() == 0, "a mesh made before it: drawn as it is, nothing placed");

        std::printf("## --- autoclusters_off: SetEnabled(false)\n");
        auto late = MakeMesh(16, Kind::Static);
        se::AutoClusters::SetEnabled(false);
        Check(!ac.Place(cr, late, look, at, true) && late->Cluster().state == State::kUnseen, "off: drawn as it is, never built");
        Check(!se::AutoClusters::Wanted(*late), "off: its coarser levels drawn");
        se::AutoClusters::SetEnabled(true);
    }
    glfwDestroyWindow(window);
    glfwTerminate();
    std::printf("## autoclusters: %s (%d failed)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}

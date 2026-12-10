#include "world/Flashlight.h"

#include <algorithm>
#include <cmath>

#include "physics/PhysicsWorld.h"
#include "world/Level.h"

namespace loco {

namespace {

float Smooth(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}


// A point of the unit disc for cell i of n, one set a bounce (a Hammersley set: evenly spread, and
// the same every time).
glm::vec2 OnDisc(int i, int n, int base) {
    float inv = 1.0f / static_cast<float>(base), f = inv, v = 0.0f;
    for (int k = i + 1; k > 0; k /= base, f *= inv) v += f * static_cast<float>(k % base);
    const float u = (static_cast<float>(i) + 0.5f) / static_cast<float>(n);
    const float r = std::sqrt(u), phi = 2.0f * kPi * v;
    return {r * std::cos(phi), r * std::sin(phi)};
}
}  // namespace

void Flashlight::Configure(const FlashlightSettings& s) {
    settings_ = s;
    const float outer = glm::radians(std::clamp(s.spillAngle, 1.0f, 80.0f));
    const float core  = glm::radians(std::clamp(s.coreAngle, 0.5f, glm::degrees(outer) - 0.5f));
    // As the shaders take them (point_lights.glsl, spotCone): each edge falls over the outer 55% of
    // its cosine's span.
    cosOuter_ = std::cos(outer), cosInner_ = cosOuter_ + (1.0f - cosOuter_) * 0.45f;
    cosCore_  = std::cos(core), cosHot_ = cosCore_ + (1.0f - cosCore_) * 0.45f;

    // The cells: a disc round the axis and two rings to the core's edge, three rings in the
    // spill. Each one's light and the way through its middle (by its light), summed in steps.
    // The core is cut finer (59 cells, no core cell over 3% of the beam): swept across an edge,
    // the light it sends on moves by one cell's share a step (torch_off_paths, the door frame).
    struct Band {
        float from, to;
        int   sectors;
    };
    const float third = (outer - core) / 3.0f;
    const Band  bands[] = {{0.0f, core / 3.0f, 3},        {core / 3.0f, core * 2.0f / 3.0f, 8},        {core * 2.0f / 3.0f, core, 12},
                           {core, core + third, 12},      {core + third, core + 2.0f * third, 12},     {core + 2.0f * third, outer, 12}};
    cells_.clear();
    beamFlux_ = 0.0f;
    int ring = 0;
    for (const Band& b : bands) {
        const float span = 2.0f * kPi / static_cast<float>(b.sectors);
        for (int k = 0; k < b.sectors; ++k) {
            // (Each ring turned half a sector from the one inside it.)
            const float phi0 = span * (static_cast<float>(k) + (ring % 2 ? 0.5f : 0.0f)) - (b.sectors > 1 ? 0.5f * span : 0.0f);
            Cell        c;
            glm::vec3   mean(0.0f);
            constexpr int kSteps = 48, kTurns = 16;
            for (int i = 0; i < kSteps; ++i) {
                const float theta = b.from + (b.to - b.from) * (static_cast<float>(i) + 0.5f) / kSteps;
                const float dTheta = (b.to - b.from) / kSteps;
                const float solid  = std::sin(theta) * dTheta * span / kTurns;
                const float w      = Profile(std::cos(theta)) * solid;
                for (int j = 0; j < kTurns; ++j) {
                    const float phi = phi0 + span * (static_cast<float>(j) + 0.5f) / kTurns;
                    c.flux += w;
                    c.solid += solid;
                    mean += w * glm::vec3(std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta));
                }
            }
            c.local = glm::length(mean) > 0.0f ? glm::normalize(mean) : glm::vec3(0.0f, 0.0f, 1.0f);
            beamFlux_ += c.flux;
            cells_.push_back(c);
        }
        ++ring;
    }
    const int n = static_cast<int>(cells_.size());
    for (int i = 0; i < n; ++i) {
        cells_[static_cast<size_t>(i)].flux *= s.intensity;
        cells_[static_cast<size_t>(i)].onward[0] = OnDisc(i, n, 2);
        cells_[static_cast<size_t>(i)].onward[1] = OnDisc(i, n, 3);
    }
    beamFlux_ *= s.intensity;
    patches_.clear();
}

float Flashlight::Profile(float c) const {
    const float s = Smooth((c - cosOuter_) / std::max(cosInner_ - cosOuter_, 1e-4f));
    const float u = Smooth((c - cosCore_) / std::max(cosHot_ - cosCore_, 1e-4f));
    return s * settings_.spill + (1.0f - s * settings_.spill) * u;
}

void Flashlight::Clear() {
    patches_.clear();
    fluxLanded_ = 0.0f;
}

float Flashlight::FluxSent(int bounce) const {
    float sum = 0.0f;
    for (const BouncePatch& p : patches_)
        if (p.bounce == bounce) sum += (p.intensity.x + p.intensity.y + p.intensity.z) / 3.0f * kPi;
    return sum;
}

void Flashlight::Add(const FlashlightHit& hit, const glm::vec3& power, float radius2, int bounce) {
    BouncePatch p;
    p.face      = hit.normal;
    p.pos       = hit.point + hit.normal * 0.05f;
    p.intensity = power / kPi;
    p.radius2   = radius2;
    p.bounce    = bounce;
    p.surface   = hit.surface;
    const float peak = std::max(p.intensity.x, std::max(p.intensity.y, p.intensity.z));
    p.range          = std::clamp(std::sqrt(peak / std::max(settings_.faint, 1e-6f)), 1.5f, 16.0f);
    patches_.push_back(p);
}

void Flashlight::Update(const glm::vec3& pos, const glm::vec3& dir, bool on, const FlashlightCast& cast) {
    patches_.clear();
    fluxLanded_ = 0.0f;
    if (!on || !cast) return;
    // The beam's frame: z along it, x level (any, looking straight up or down).
    const glm::vec3 z = glm::normalize(dir);
    glm::vec3       x = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), z);
    x                 = glm::length(x) > 1e-3f ? glm::normalize(x) : glm::vec3(1.0f, 0.0f, 0.0f);
    const glm::vec3 y = glm::cross(z, x);

    for (const Cell& cell : cells_) {
        FlashlightHit   hit;
        const glm::vec3 d = x * cell.local.x + y * cell.local.y + z * cell.local.z;
        if (!cast(pos, pos + d * settings_.range, hit) || !hit.sends) continue;
        // What falls on it: the cell's light, less what glass took and the beam's fall to its
        // range (the same window the shaders use, so it sends on what it was lit with).
        const float dist = glm::length(hit.point - pos);
        const float f    = dist * dist / (settings_.range * settings_.range);
        const float win  = std::clamp(1.0f - f * f, 0.0f, 1.0f);
        const float flux = cell.flux * std::clamp(hit.through, 0.0f, 1.0f) * win * win;
        fluxLanded_ += flux;
        const glm::vec3 power = flux * settings_.color * glm::clamp(hit.albedo, glm::vec3(0.0f), glm::vec3(1.0f));
        if (settings_.bounces < 1 || power.x + power.y + power.z <= 1e-7f) continue;
        // The patch it lights: the cell's angle across, this far off, wider where the beam grazes.
        const float area = cell.solid * dist * dist / std::max(glm::dot(hit.normal, -d), 0.2f);
        Add(hit, power, std::max(area / kPi, 0.0025f), 1);
        // And on: the same patch's light, one ray a bounce.
        for (int bounce = 2; bounce <= settings_.bounces && bounce <= 3; ++bounce) {
            const BouncePatch from = patches_.back();
            const size_t      had  = patches_.size();
            Follow(from, cell.onward[bounce - 2], bounce, cast);
            if (patches_.size() == had) break;
        }
    }
}

void Flashlight::Follow(const BouncePatch& from, const glm::vec2& disc, int bounce, const FlashlightCast& cast) {
    const glm::vec3 n = from.face;
    const glm::vec3 t = glm::normalize(glm::cross(n, std::abs(n.y) < 0.95f ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f)));
    const glm::vec3 b = glm::cross(n, t);
    const glm::vec3 d = t * disc.x + b * disc.y + n * std::sqrt(std::max(1.0f - glm::dot(disc, disc), 0.0f));
    FlashlightHit   hit;
    if (!cast(from.pos, from.pos + d * 40.0f, hit) || !hit.sends) return;
    const glm::vec3 power = from.Power() * std::clamp(hit.through, 0.0f, 1.0f) * glm::clamp(hit.albedo, glm::vec3(0.0f), glm::vec3(1.0f));
    if (power.x + power.y + power.z <= 1e-7f) return;
    // One ray stands for all the patch sends, spread over half of all directions: what it lights
    // there is as wide as it is far, and is taken so.
    const float wide = std::clamp(0.5f * glm::length(hit.point - from.pos), 0.3f, 1.5f);
    Add(hit, power, wide * wide, bounce);
}

glm::vec3 PatchLight(const std::vector<BouncePatch>& patches, const glm::vec3& p, const glm::vec3& n,
                     const std::function<bool(const glm::vec3&, const glm::vec3&)>& hidden) {
    glm::vec3 sum(0.0f);
    for (const BouncePatch& l : patches) {
        const glm::vec3 to = l.pos - p;
        const float     d2 = glm::dot(to, to);
        if (d2 >= l.range * l.range || d2 < 1e-10f) continue;
        const glm::vec3 w    = to / std::sqrt(d2);
        const float     out  = glm::dot(l.face, -w), in = glm::dot(n, w);
        if (out <= 0.0f || in <= 0.0f) continue;
        const float f   = d2 / (l.range * l.range);
        const float win = std::clamp(1.0f - f * f, 0.0f, 1.0f);
        if (hidden && hidden(p, l.pos)) continue;
        sum += l.intensity * (out * in * win * win / (d2 + l.radius2));
    }
    return sum;
}

std::vector<int> BoxesByBody(const Level& level) {
    std::vector<int> map;
    for (size_t i = 0; i < level.boxes.size(); ++i) {
        const int body = level.boxes[i].body;
        if (body < 0) continue;
        if (static_cast<size_t>(body) >= map.size()) map.resize(static_cast<size_t>(body) + 1, -1);
        map[static_cast<size_t>(body)] = static_cast<int>(i);
    }
    return map;
}

glm::vec3 BoxAlbedo(const LevelBox& b) {
    if (b.glass) return glm::vec3(0.0f);
    return glm::min(b.color, glm::vec3(0.92f)) * (b.surface == Surface::Metal ? 0.6f : 1.0f);
}

FlashlightCast LevelFlashlightCast(const PhysicsWorld& physics, const Level& level, const std::vector<int>& boxOfBody, int holder) {
    return [&physics, &level, &boxOfBody, holder](const glm::vec3& from, const glm::vec3& to, FlashlightHit& out) {
        const glm::vec3 dir     = glm::normalize(to - from);
        glm::vec3       start   = from;
        int             ignore  = -1;
        float           through = 1.0f;
        constexpr int   kMask   = Layer::Static | Layer::Prop | Layer::Ragdoll | Layer::Vehicle;
        for (int i = 0; i < 6; ++i) {
            RayHit hit;
            if (!physics.Raycast(start, to, hit, kMask, ignore)) return false;
            const bool own = (hit.tag.kind == BodyKind::RagdollBone || hit.tag.kind == BodyKind::Character) && hit.tag.owner == holder;
            const int  box = hit.tag.kind == BodyKind::World && hit.body >= 0 && static_cast<size_t>(hit.body) < boxOfBody.size()
                                 ? boxOfBody[static_cast<size_t>(hit.body)] : -1;
            const LevelBox* b = box >= 0 ? &level.boxes[static_cast<size_t>(box)] : nullptr;
            if (own || (b && b->glass)) {
                if (!own) through *= 0.85f;
                start  = hit.point + dir * 0.01f;
                ignore = hit.body;
                continue;
            }
            out         = FlashlightHit{};
            out.point   = hit.point;
            out.normal  = glm::dot(hit.normal, dir) > 0.0f ? -hit.normal : hit.normal;
            out.through = through;
            out.surface = box >= 0 ? box : -2 - hit.body;
            out.sends   = hit.tag.kind == BodyKind::World;
            out.albedo  = b ? BoxAlbedo(*b) : glm::vec3(0.3f);
            return true;
        }
        return false;
    };
}

}  // namespace loco

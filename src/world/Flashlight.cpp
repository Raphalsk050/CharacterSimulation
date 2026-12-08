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
}  // namespace

void Flashlight::Configure(const FlashlightSettings& s) {
    settings_ = s;
    const float outer = glm::radians(std::clamp(s.spillAngle, 1.0f, 80.0f));
    const float core  = glm::radians(std::clamp(s.coreAngle, 0.5f, glm::degrees(outer) - 0.5f));
    // As the shaders take them (point_lights.glsl, spotCone): each edge falls over the outer 55% of
    // its cosine's span.
    cosOuter_ = std::cos(outer), cosInner_ = cosOuter_ + (1.0f - cosOuter_) * 0.45f;
    cosCore_  = std::cos(core), cosHot_ = cosCore_ + (1.0f - cosCore_) * 0.45f;

    // The cells: a disc round the axis to half the core's angle, 6 to the core's edge, 8 in the
    // spill. Each one's light and the way through its middle (by its light), summed in steps.
    struct Band {
        float from, to;
        int   sectors;
    };
    const Band bands[] = {{0.0f, core * 0.5f, 1}, {core * 0.5f, core, 6}, {core, outer, 8}};
    cells_.clear();
    beamFlux_ = 0.0f;
    for (const Band& b : bands) {
        const float span = 2.0f * kPi / static_cast<float>(b.sectors);
        for (int k = 0; k < b.sectors; ++k) {
            const float phi0 = span * static_cast<float>(k) - (b.sectors > 1 ? 0.5f * span : 0.0f);
            Cell        c;
            glm::vec3   mean(0.0f);
            constexpr int kSteps = 48, kTurns = 16;
            for (int i = 0; i < kSteps; ++i) {
                const float theta = b.from + (b.to - b.from) * (static_cast<float>(i) + 0.5f) / kSteps;
                const float dTheta = (b.to - b.from) / kSteps;
                const float w      = Profile(std::cos(theta)) * std::sin(theta) * dTheta;
                for (int j = 0; j < kTurns; ++j) {
                    const float phi = phi0 + span * (static_cast<float>(j) + 0.5f) / kTurns;
                    const float dw  = w * span / kTurns;
                    c.flux += dw;
                    mean += dw * glm::vec3(std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta));
                }
            }
            c.local = glm::length(mean) > 0.0f ? glm::normalize(mean) : glm::vec3(0.0f, 0.0f, 1.0f);
            beamFlux_ += c.flux;
            cells_.push_back(c);
        }
    }
    for (Cell& c : cells_) c.flux *= s.intensity;
    beamFlux_ *= s.intensity;
    patches_.assign(cells_.size(), Patch{});
    fading_.clear();
    lamps_.clear();
}

float Flashlight::Profile(float c) const {
    const float s = Smooth((c - cosOuter_) / std::max(cosInner_ - cosOuter_, 1e-4f));
    const float u = Smooth((c - cosCore_) / std::max(cosHot_ - cosCore_, 1e-4f));
    return s * settings_.spill + (1.0f - s * settings_.spill) * u;
}

void Flashlight::Clear() {
    patches_.assign(cells_.size(), Patch{});
    fading_.clear();
    lamps_.clear();
    fluxLanded_ = fluxSent_ = 0.0f;
}

void Flashlight::Update(const glm::vec3& pos, const glm::vec3& dir, bool on, float dt, const FlashlightCast& cast) {
    const float grow = 1.0f - std::exp(-std::max(dt, 0.0f) / std::max(settings_.fade, 1e-3f));
    for (Patch& f : fading_) f.weight *= 1.0f - grow;
    fading_.erase(std::remove_if(fading_.begin(), fading_.end(), [](const Patch& f) { return f.weight < 0.01f; }), fading_.end());

    // The beam's frame: z along it, x level (any, looking straight up or down).
    const glm::vec3 z = glm::normalize(dir);
    glm::vec3       x = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), z);
    x                 = glm::length(x) > 1e-3f ? glm::normalize(x) : glm::vec3(1.0f, 0.0f, 0.0f);
    const glm::vec3 y = glm::cross(z, x);

    fluxLanded_ = 0.0f;
    for (size_t i = 0; i < cells_.size(); ++i) {
        Patch         next;
        FlashlightHit hit;
        const glm::vec3 d = x * cells_[i].local.x + y * cells_[i].local.y + z * cells_[i].local.z;
        if (on && cast && cast(pos, pos + d * settings_.range, hit) && hit.sends) {
            // What falls on it: the cell's light, less what glass took and the beam's fall to its
            // range (the same window the shaders use, so it sends on what it was lit with).
            next.dist         = glm::length(hit.point - pos);
            const float f     = next.dist * next.dist / (settings_.range * settings_.range);
            const float win   = std::clamp(1.0f - f * f, 0.0f, 1.0f);
            next.live         = true;
            next.point        = hit.point;
            next.normal       = hit.normal;
            next.albedo       = glm::clamp(hit.albedo, glm::vec3(0.0f), glm::vec3(1.0f));
            next.surface      = hit.surface;
            next.flux         = cells_[i].flux * std::clamp(hit.through, 0.0f, 1.0f) * win * win;
            fluxLanded_      += next.flux;
        }
        Patch& was = patches_[i];
        // The same patch moved on (the beam swinging along a wall), or a jump: to another surface,
        // or across a step in depth (the edge of a door frame), where it fades over.
        const bool same = was.live && next.live && was.surface == next.surface && glm::dot(was.normal, next.normal) > 0.9f &&
                          std::abs(next.dist - was.dist) < 0.15f * was.dist + 0.1f;
        if (same) {
            next.weight = was.weight + (1.0f - was.weight) * grow;
        } else {
            if (was.live && was.weight >= 0.01f && fading_.size() < 32) {
                fading_.push_back(was);
                fading_.back().weight *= 1.0f - grow;
            }
            next.weight = grow;
        }
        was = next;
    }
    Emit();
}

void Flashlight::Emit() {
    struct Sum {
        int       surface = -1;
        glm::vec3 point{0.0f}, normal{0.0f}, albedo{0.0f}, at{0.0f};
        float     flux = 0.0f;
    };
    std::vector<const Patch*> all;
    for (const Patch& p : patches_)
        if (p.live && p.weight > 0.0f) all.push_back(&p);
    for (const Patch& p : fading_) all.push_back(&p);
    std::sort(all.begin(), all.end(), [](const Patch* a, const Patch* b) { return a->flux * a->weight > b->flux * b->weight; });

    // Into the nearest patch of the same surface close enough (closer for what is near the torch:
    // far off a lit patch is broad, and so is what sees it), else a lamp of its own.
    std::vector<Sum> sums;
    auto add = [](Sum& s, const glm::vec3& point, const glm::vec3& normal, const glm::vec3& albedo, float f) {
        s.point += point * f;
        s.normal += normal * f;
        s.albedo += albedo * f;
        s.flux += f;
        s.at = s.point / s.flux;
    };
    auto nearest = [&sums](int surface, const glm::vec3& normal, const glm::vec3& point, float within, size_t among) {
        Sum*  best = nullptr;
        float d    = within;
        for (size_t i = 0; i < among; ++i) {
            Sum& s = sums[i];
            if (s.surface != surface || glm::dot(glm::normalize(s.normal), normal) < 0.95f) continue;
            if (const float e = glm::length(s.at - point); e < d) best = &s, d = e;
        }
        return best;
    };
    for (const Patch* p : all) {
        const float f = p->flux * p->weight;
        if (f <= 0.0f) continue;
        Sum* into = nearest(p->surface, p->normal, p->point, std::max(settings_.mergeDistance, settings_.mergeShare * p->dist), sums.size());
        if (!into) {
            sums.push_back(Sum{p->surface});
            into = &sums.back();
        }
        add(*into, p->point, p->normal, p->albedo, f);
    }
    std::sort(sums.begin(), sums.end(), [](const Sum& a, const Sum& b) { return a.flux * (a.albedo.x + a.albedo.y + a.albedo.z) > b.flux * (b.albedo.x + b.albedo.y + b.albedo.z); });
    // Past the cap, what is left goes to the nearest lamp kept on its surface (else it is lost).
    const size_t keep = static_cast<size_t>(std::max(settings_.maxLamps, 0));
    if (sums.size() > keep) {
        for (size_t i = keep; i < sums.size(); ++i) {
            const Sum& s = sums[i];
            if (Sum* into = nearest(s.surface, glm::normalize(s.normal), s.at, 1e9f, keep)) add(*into, s.point / s.flux, s.normal / s.flux, s.albedo / s.flux, s.flux);
        }
        sums.resize(keep);
    }

    lamps_.clear();
    fluxSent_ = 0.0f;
    for (const Sum& s : sums) {
        if (static_cast<int>(lamps_.size()) >= settings_.maxLamps) break;
        const glm::vec3 albedo = s.albedo / s.flux;
        const glm::vec3 tint   = albedo * settings_.color;
        if (tint.x + tint.y + tint.z <= 1e-4f) continue;
        BounceLamp l;
        l.face      = glm::normalize(s.normal);
        l.pos       = s.at + l.face * 0.05f;
        l.color     = tint;
        l.intensity = s.flux / kPi;
        l.flux      = s.flux * (tint.x + tint.y + tint.z) / 3.0f;
        // Out to where it lights what faces it with 0.004, a tenth of the night's sky light
        // (RenderSettings::nightIbl).
        const float peak = l.intensity * std::max(tint.x, std::max(tint.y, tint.z));
        l.range          = std::clamp(std::sqrt(peak / 0.004f), 1.0f, 10.0f);
        fluxSent_ += l.flux;
        lamps_.push_back(l);
    }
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
            // (As the bake takes it: LightBake.cpp, the boxes' albedo.)
            out.albedo  = b ? glm::min(b->color, glm::vec3(0.92f)) * (b->surface == Surface::Metal ? 0.6f : 1.0f) : glm::vec3(0.3f);
            return true;
        }
        return false;
    };
}

}  // namespace loco

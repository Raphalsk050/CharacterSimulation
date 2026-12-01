#include "vehicle/VehicleBody.h"

#include <numeric>
#include <unordered_map>

namespace loco {

namespace {

struct Key {
    int  x, y, z;
    bool operator==(const Key& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct KeyHash {
    size_t operator()(const Key& k) const {
        return static_cast<size_t>(k.x) * 73856093u ^ static_cast<size_t>(k.y) * 19349663u ^ static_cast<size_t>(k.z) * 83492791u;
    }
};
Key Quantize(const glm::vec3& p) {
    return {static_cast<int>(std::lround(p.x * 5000.0f)), static_cast<int>(std::lround(p.y * 5000.0f)), static_cast<int>(std::lround(p.z * 5000.0f))};
}

// Three numbers in -1..1 that depend only on where the vertex was built, and change smoothly from
// one place to the next: crumpled sheet metal is not a smooth bowl, but neither is it tin foil.
// It buckles in folds a hand or two wide, with smaller creases on them. (Every vertex used to get
// a number of its own: each a different way from the one beside it, and a wing that had been hit
// was a field of spikes.) Vertices that share a place get the same wrinkle.
glm::vec3 Wrinkle(const glm::vec3& rest) {
    auto corner = [](int x, int y, int z, uint32_t salt) {
        uint32_t h = static_cast<uint32_t>(x) * 73856093u ^ static_cast<uint32_t>(y) * 19349663u ^ static_cast<uint32_t>(z) * 83492791u ^ salt * 2654435761u;
        h ^= h >> 15, h *= 0x2c1b3c6du, h ^= h >> 12, h *= 0x297a2d39u, h ^= h >> 15;
        return static_cast<float>(h & 0xFFFF) / 32767.5f - 1.0f;
    };
    // Smooth between the corners of a grid `cell` metres wide.
    auto field = [&](float cell, uint32_t salt) {
        const glm::vec3 p = rest / cell, f0 = glm::floor(p), t = p - f0, u = t * t * (3.0f - 2.0f * t);
        const int       x = static_cast<int>(f0.x), y = static_cast<int>(f0.y), z = static_cast<int>(f0.z);
        float           v = 0.0f;
        for (int k = 0; k < 8; ++k) {
            const int   dx = k & 1, dy = (k >> 1) & 1, dz = (k >> 2) & 1;
            const float w  = (dx ? u.x : 1.0f - u.x) * (dy ? u.y : 1.0f - u.y) * (dz ? u.z : 1.0f - u.z);
            v += w * corner(x + dx, y + dy, z + dz, salt);
        }
        return v;
    };
    glm::vec3 out;
    for (int c = 0; c < 3; ++c) out[c] = 0.75f * field(0.16f, 11u + static_cast<uint32_t>(c)) + 0.25f * field(0.055f, 31u + static_cast<uint32_t>(c));
    return out;
}

bool Hinged(PartKind k) { return k == PartKind::Door || k == PartKind::Hood || k == PartKind::Trunk; }
bool Dents(PartKind k) { return k != PartKind::Wheel && k != PartKind::SteeringWheel; }

int Find(std::vector<int>& parent, int a) {
    while (parent[static_cast<size_t>(a)] != a) a = parent[static_cast<size_t>(a)] = parent[static_cast<size_t>(parent[static_cast<size_t>(a)])];
    return a;
}

}  // namespace

void VehicleBody::Init(const VehicleModel* model, const CrushSpec& crush) {
    model_ = model;
    crush_ = crush;
    parts_.clear();
    parts_.resize(model->parts.size());
    for (size_t pi = 0; pi < model->parts.size(); ++pi) {
        const CarPart& src = model->parts[pi];
        LivePart&      lp  = parts_[pi];
        std::unordered_map<Key, uint32_t, KeyHash> weld;
        int                                        paneBase = 0;
        for (const CarMesh& sm : src.meshes) {
            LiveMesh lm;
            lm.glass   = model->materials[static_cast<size_t>(sm.material)].glass;
            lm.indices = sm.indices;
            lm.positions.reserve(sm.vertices.size());
            lm.normals.reserve(sm.vertices.size());
            lm.weld.reserve(sm.vertices.size());
            for (const CarVertex& v : sm.vertices) {
                lm.positions.push_back(v.pos);
                lm.normals.push_back(v.normal);
                auto it = weld.find(Quantize(v.pos));
                if (it == weld.end()) it = weld.emplace(Quantize(v.pos), static_cast<uint32_t>(weld.size())).first;
                lm.weld.push_back(it->second);
            }
            lm.pane.assign(sm.indices.size() / 3, -1);
            if (lm.glass) {
                // Panes: triangles joined through shared positions are one sheet of glass.
                std::vector<int> parent(weld.size());
                std::iota(parent.begin(), parent.end(), 0);
                for (size_t t = 0; t + 2 < sm.indices.size(); t += 3) {
                    int a = Find(parent, static_cast<int>(lm.weld[sm.indices[t]]));
                    int b = Find(parent, static_cast<int>(lm.weld[sm.indices[t + 1]]));
                    int c = Find(parent, static_cast<int>(lm.weld[sm.indices[t + 2]]));
                    parent[static_cast<size_t>(b)] = a;
                    parent[static_cast<size_t>(Find(parent, c))] = a;
                }
                std::unordered_map<int, int> ids;
                for (size_t t = 0; t < lm.pane.size(); ++t) {
                    int  root = Find(parent, static_cast<int>(lm.weld[sm.indices[t * 3]]));
                    auto it   = ids.find(root);
                    if (it == ids.end()) it = ids.emplace(root, paneBase + static_cast<int>(ids.size())).first;
                    lm.pane[t] = it->second;
                }
                paneBase += static_cast<int>(ids.size());
            }
            lp.meshes.push_back(std::move(lm));
        }
        lp.paneCount = paneBase;
        lp.weldCount = static_cast<uint32_t>(weld.size());
        lp.restNormal.assign(lp.weldCount, glm::vec3(0.0f));
        for (size_t mi = 0; mi < src.meshes.size(); ++mi) {
            const CarMesh&  sm = src.meshes[mi];
            const LiveMesh& lm = lp.meshes[mi];
            for (size_t t = 0; t + 2 < sm.indices.size(); t += 3) {
                uint32_t  a = sm.indices[t], b = sm.indices[t + 1], c = sm.indices[t + 2];
                glm::vec3 n = glm::cross(sm.vertices[b].pos - sm.vertices[a].pos, sm.vertices[c].pos - sm.vertices[a].pos);
                lp.restNormal[lm.weld[a]] += n;
                lp.restNormal[lm.weld[b]] += n;
                lp.restNormal[lm.weld[c]] += n;
            }
        }
    }
    hull_ = hullRest_ = model->hull;
    hullDirty_        = false;
    totalDamage_      = 0.0f;
    pendingDetach_.clear();
    // The passenger cell: from behind the rearmost seat to the firewall ahead of the front one.
    cabinMin_ = -0.8f, cabinMax_ = 0.8f;
    if (!model->seats.empty()) {
        cabinMin_ = 1e9f, cabinMax_ = -1e9f;
        for (const auto& s : model->seats) {
            cabinMin_ = std::min(cabinMin_, s.hip.z - 0.55f);
            cabinMax_ = std::max(cabinMax_, s.hip.z + 0.90f);
        }
    }
}

void VehicleBody::Repair() {
    if (model_) Init(model_, crush_);
    for (auto& p : parts_) {
        for (auto& m : p.meshes) m.verticesDirty = m.indicesDirty = true;
    }
    hullDirty_ = true;
}

float VehicleBody::Stiffness(const glm::vec3& p, const glm::vec3& dir) const {
    const float edge = 0.35f;
    float       in   = SmoothStep01((p.z - cabinMin_) / edge) * SmoothStep01((cabinMax_ - p.z) / edge);
    return Lerp(1.0f, Lerp(crush_.cabin, crush_.cabinSide, dir.x * dir.x), in);
}

Xform VehicleBody::PartLocal(int part) const {
    const CarPart&  mp = model_->parts[static_cast<size_t>(part)];
    const LivePart& lp = parts_[static_cast<size_t>(part)];
    if (!Hinged(mp.kind) || lp.angle == 0.0f) return {};
    glm::quat rot = glm::angleAxis(lp.angle, mp.axis);
    return {mp.pivot - rot * mp.pivot, rot};
}

void VehicleBody::RecomputeNormals(LivePart& lp) {
    const CarPart& src = model_->parts[static_cast<size_t>(&lp - parts_.data())];
    std::vector<glm::vec3> now(lp.weldCount, glm::vec3(0.0f));
    for (size_t mi = 0; mi < src.meshes.size(); ++mi) {
        const CarMesh&  sm = src.meshes[mi];
        const LiveMesh& lm = lp.meshes[mi];
        for (size_t t = 0; t + 2 < sm.indices.size(); t += 3) {
            uint32_t  a = sm.indices[t], b = sm.indices[t + 1], c = sm.indices[t + 2];
            glm::vec3 n = glm::cross(lm.positions[b] - lm.positions[a], lm.positions[c] - lm.positions[a]);
            now[lm.weld[a]] += n;
            now[lm.weld[b]] += n;
            now[lm.weld[c]] += n;
        }
    }
    // Turn each vertex's own normal by how much the surface around it turned: hard edges and
    // smoothing groups stay what the artist made them.
    for (size_t mi = 0; mi < src.meshes.size(); ++mi) {
        const CarMesh& sm = src.meshes[mi];
        LiveMesh&      lm = lp.meshes[mi];
        if (!lm.verticesDirty) continue;
        for (size_t v = 0; v < sm.vertices.size(); ++v) {
            const glm::vec3 &r = lp.restNormal[lm.weld[v]], &n = now[lm.weld[v]];
            if (glm::dot(r, r) < 1e-16f || glm::dot(n, n) < 1e-16f) continue;
            lm.normals[v] = glm::normalize(FromTo(r, n) * sm.vertices[v].normal);
        }
    }
}

void VehicleBody::BreakGlassNear(const glm::vec3& point, float radius, DentReport* report) {
    for (size_t pi = 0; pi < parts_.size(); ++pi) {
        LivePart& lp = parts_[pi];
        if (lp.latch == LatchState::Detached || lp.paneCount == 0) continue;
        glm::vec3 local = PartLocal(static_cast<int>(pi)).Inverse().Apply(point);
        for (LiveMesh& lm : lp.meshes) {
            if (!lm.glass || lm.indices.empty()) continue;
            const CarMesh&   sm = model_->parts[pi].meshes[static_cast<size_t>(&lm - lp.meshes.data())];
            std::vector<int> hit;
            for (size_t t = 0; t < lm.pane.size(); ++t) {
                if (lm.pane[t] < 0 || std::find(hit.begin(), hit.end(), lm.pane[t]) != hit.end()) continue;
                for (int k = 0; k < 3; ++k) {
                    if (glm::distance(lm.positions[sm.indices[t * 3 + static_cast<size_t>(k)]], local) < radius) {
                        hit.push_back(lm.pane[t]);
                        break;
                    }
                }
            }
            if (hit.empty()) continue;
            std::vector<uint32_t> keep;
            for (size_t t = 0; t < lm.pane.size(); ++t) {
                if (lm.pane[t] >= 0 && std::find(hit.begin(), hit.end(), lm.pane[t]) != hit.end()) {
                    lm.pane[t] = -2;  // gone
                    continue;
                }
                if (lm.pane[t] == -2) continue;
                keep.push_back(sm.indices[t * 3]);
                keep.push_back(sm.indices[t * 3 + 1]);
                keep.push_back(sm.indices[t * 3 + 2]);
            }
            lm.indices.swap(keep);
            lm.indicesDirty = true;
            lp.brokenPanes += static_cast<int>(hit.size());
            if (report) report->panesBroken += static_cast<int>(hit.size());
        }
    }
}

DentReport VehicleBody::Impact(const glm::vec3& pointIn, const glm::vec3& dirIn, float crashSpeed, float radiusScale, float already) {
    DentReport report;
    if (!model_) return report;
    const float over = std::max(crashSpeed - crush_.threshold, 0.0f) - std::max(already - crush_.threshold, 0.0f);
    if (over <= 0.0f) return report;
    const glm::vec3 dir    = SafeNormalize(dirIn, -kFwd);
    // The physics touches the collision hull, which stands a little off the sheet metal. Slide
    // the point along the push until it is level with the nearest piece of the body, or the
    // dent would be centred in the air.
    glm::vec3 point = pointIn;
    {
        float     best = 1.0f;
        glm::vec3 closest = pointIn;
        for (size_t pi = 0; pi < parts_.size(); ++pi) {
            const CarPart& mp = model_->parts[pi];
            if (!Dents(mp.kind) || parts_[pi].latch == LatchState::Detached) continue;
            Xform     local = PartLocal(static_cast<int>(pi));
            glm::vec3 c     = local.Inverse().Apply(pointIn);
            if (glm::length(glm::max(glm::abs(c - mp.centre) - mp.half, glm::vec3(0.0f))) > best) continue;
            for (const LiveMesh& lm : parts_[pi].meshes) {
                for (const glm::vec3& v : lm.positions) {
                    float d2 = glm::dot(v - c, v - c);
                    if (d2 < best * best) {
                        best = std::sqrt(d2);
                        closest = local.Apply(v);
                    }
                }
            }
        }
        point += dir * glm::dot(closest - pointIn, dir);
    }
    const float     depth0 = over * crush_.depthPerMs * (radiusScale < 1.0f ? 0.5f : 1.0f);
    const float     radius = std::clamp(crush_.radius * std::sqrt(crashSpeed / 10.0f), 0.30f, 1.25f) * radiusScale;

    for (size_t pi = 0; pi < parts_.size(); ++pi) {
        const CarPart& mp = model_->parts[pi];
        LivePart&      lp = parts_[pi];
        if (!Dents(mp.kind) || lp.latch == LatchState::Detached) continue;
        Xform     inv    = PartLocal(static_cast<int>(pi)).Inverse();
        glm::vec3 centre = inv.Apply(point), push = inv.rot * dir;
        // Outside the part's box by more than the radius: nothing to do.
        glm::vec3 d = glm::max(glm::abs(centre - mp.centre) - mp.half, glm::vec3(0.0f));
        if (glm::length(d) > radius) continue;
        float partHit = 0.0f, glassMove = 0.0f;
        for (size_t mi = 0; mi < lp.meshes.size(); ++mi) {
            LiveMesh&      lm = lp.meshes[mi];
            const CarMesh& sm = mp.meshes[mi];
            for (size_t v = 0; v < lm.positions.size(); ++v) {
                float r = glm::distance(lm.positions[v], centre);
                if (r >= radius) continue;
                float           q     = r / radius, w = (1.0f - q * q) * (1.0f - q * q);
                const glm::vec3 rest  = sm.vertices[v].pos;
                float           stiff = Stiffness(rest, push);
                float           move  = depth0 * w * stiff;
                if (move < 1e-4f) continue;
                // (Folds across the push more than along it: metal pushed in buckles sideways.)
                const glm::vec3 fold = Wrinkle(rest);
                glm::vec3 next = lm.positions[v] + push * move + (fold - push * (0.6f * glm::dot(fold, push))) * (move * 0.30f);
                float     off  = glm::distance(next, rest), limit = crush_.maxDepth * stiff;
                if (off > limit) next = rest + (next - rest) * (limit / off);
                float moved = glm::distance(next, lm.positions[v]);
                if (moved < 1e-5f) continue;
                lm.positions[v]  = next;
                lm.verticesDirty = true;
                partHit          = std::max(partHit, moved);
                lp.maxDent       = std::max(lp.maxDent, std::min(off, limit));
                if (lm.glass) glassMove = std::max(glassMove, moved);
                ++report.vertices;
            }
        }
        if (partHit <= 0.0f) continue;
        report.depth = std::max(report.depth, partHit);
        RecomputeNormals(lp);
        float before = lp.damage;
        lp.damage += partHit;
        if (glassMove > 0.02f) BreakGlassNear(point, radius * 0.8f, &report);
        if (Hinged(mp.kind)) {
            if (lp.damage >= crush_.partOff && before < crush_.partOff) {
                pendingDetach_.push_back(static_cast<int>(pi));
                ++report.partsDetached;
            } else if (lp.damage >= crush_.partLoose && before < crush_.partLoose) {
                // The latch gives: the part is free to swing from now on.
                if (lp.latch == LatchState::Latched) {
                    lp.latch    = LatchState::Free;
                    lp.velocity = 1.5f;
                }
                lp.driven = false;
                lp.jammed = false;
                ++report.partsLoosened;
            } else if (mp.kind == PartKind::Door && lp.damage >= crush_.partLoose * 0.55f && lp.latch == LatchState::Latched) {
                lp.jammed = true;  // bent in its frame
            }
        }
    }
    // The collision hull follows the same field (no wrinkles: it is a handful of points).
    // The hull has few points, far apart: what counts for them is how far they are from the line
    // of the hit, over a wider reach, so the face that was hit moves back as a whole.
    const float reach = radius * 1.7f;
    for (size_t i = 0; i < hull_.size(); ++i) {
        glm::vec3 rel = hull_[i] - point;
        float     along = glm::dot(rel, dir);
        if (along < -0.25f || along > radius) continue;  // behind the hit, or already past the dent
        float r = glm::length(rel - dir * along);
        if (r >= reach) continue;
        float q = r / reach, w = (1.0f - q * q) * (1.0f - q * q), stiff = Stiffness(hullRest_[i], dir);
        glm::vec3 next = hull_[i] + dir * (depth0 * w * stiff);
        float     off  = glm::distance(next, hullRest_[i]), limit = crush_.maxDepth * stiff;
        if (off > limit) next = hullRest_[i] + (next - hullRest_[i]) * (limit / off);
        if (glm::distance(next, hull_[i]) > 0.004f) {
            hull_[i]   = next;
            hullDirty_ = true;
        }
    }
    totalDamage_ += report.depth;
    return report;
}

float VehicleBody::MaxDent() const {
    float m = 0.0f;
    for (const auto& p : parts_) m = std::max(m, p.maxDent);
    return m;
}

glm::vec3 VehicleBody::Shrink() const {
    glm::vec3 lo0(1e9f), hi0(-1e9f), lo1(1e9f), hi1(-1e9f);
    for (size_t i = 0; i < hull_.size(); ++i) {
        lo0 = glm::min(lo0, hullRest_[i]), hi0 = glm::max(hi0, hullRest_[i]);
        lo1 = glm::min(lo1, hull_[i]), hi1 = glm::max(hi1, hull_[i]);
    }
    return hull_.empty() ? glm::vec3(0.0f) : (hi0 - lo0) - (hi1 - lo1);
}

std::vector<int> VehicleBody::TakeDetached() {
    std::vector<int> out;
    out.swap(pendingDetach_);
    for (int p : out) {
        LivePart& lp  = parts_[static_cast<size_t>(p)];
        lp.looseFrame = PartLocal(p);
        lp.latch      = LatchState::Detached;
        lp.driven     = false;
    }
    return out;
}

void VehicleBody::Drive(int part, float target, float speed) {
    LivePart& lp = parts_[static_cast<size_t>(part)];
    if (lp.latch == LatchState::Detached || (lp.jammed && lp.latch == LatchState::Latched)) return;
    lp.latch      = LatchState::Free;
    lp.driven     = true;
    lp.target     = std::clamp(target, 0.0f, model_->parts[static_cast<size_t>(part)].openAngle);
    lp.driveSpeed = speed;
}

void VehicleBody::Release(int part) {
    LivePart& lp = parts_[static_cast<size_t>(part)];
    if (lp.latch == LatchState::Detached) return;
    lp.driven = false;
    if (lp.angle < 0.04f && lp.damage < crush_.partLoose) {
        lp.latch = LatchState::Latched;
        lp.angle = lp.velocity = 0.0f;
    }
}

void VehicleBody::Unlatch(int part) {
    LivePart& lp = parts_[static_cast<size_t>(part)];
    if (lp.latch == LatchState::Latched && !lp.jammed) lp.latch = LatchState::Free;
}

void VehicleBody::UpdateHinges(float dt, const glm::vec3& accel, const glm::vec3& wind, float gravity) {
    if (!model_) return;
    // `gravity` is the length of g; in car space it points along -up of the world, which the
    // caller folds into `accel` (accel = the car's acceleration minus gravity, i.e. what an
    // accelerometer bolted to the car reads).
    (void)gravity;
    for (size_t pi = 0; pi < parts_.size(); ++pi) {
        const CarPart& mp = model_->parts[pi];
        LivePart&      lp = parts_[pi];
        if (!Hinged(mp.kind) || lp.latch == LatchState::Detached) continue;
        if (lp.latch == LatchState::Latched) {
            lp.angle = lp.velocity = 0.0f;
            continue;
        }
        if (lp.driven) {
            float before = lp.angle;
            float step   = lp.driveSpeed * dt;
            lp.angle += std::clamp(lp.target - lp.angle, -step, step);
            lp.velocity = dt > 0.0f ? (lp.angle - before) / dt : 0.0f;
            continue;
        }
        const glm::vec3 a    = mp.axis;
        const glm::quat rot  = glm::angleAxis(lp.angle, a);
        glm::vec3       arm0 = mp.centre - mp.pivot;
        glm::vec3       arm  = rot * arm0;
        glm::vec3       perp = arm - a * glm::dot(arm, a);
        float           inertia = std::max(mp.mass * (4.0f / 3.0f) * glm::dot(perp, perp), 0.05f);
        // What pushes on it: the car accelerating under it (and gravity), and the wind.
        glm::vec3 force = -accel * mp.mass;
        {
            // The panel faces along its thinnest dimension.
            glm::vec3 n(0.0f);
            int       thin = mp.half.x < mp.half.y ? (mp.half.x < mp.half.z ? 0 : 2) : (mp.half.y < mp.half.z ? 1 : 2);
            n[thin]        = 1.0f;
            n              = rot * n;
            float area     = 4.0f * mp.half[(thin + 1) % 3] * mp.half[(thin + 2) % 3] * 0.8f;
            float vn       = glm::dot(wind, n);
            force += n * (0.5f * 1.225f * area * 1.1f * vn * std::abs(vn));
        }
        float torque = glm::dot(a, glm::cross(arm, force));
        torque -= inertia * 1.2f * lp.velocity;  // hinge friction and the check strap
        float hold = mp.mass * 9.81f * 0.04f * glm::length(perp);
        if (std::abs(lp.velocity) < 0.05f && std::abs(torque) < hold) {
            lp.velocity = 0.0f;
        } else {
            lp.velocity += torque / inertia * dt;
            lp.velocity = std::clamp(lp.velocity, -14.0f, 14.0f);
            lp.angle += lp.velocity * dt;
        }
        if (lp.angle <= 0.0f) {
            lp.angle = 0.0f;
            if (lp.damage < crush_.partLoose && lp.velocity < -0.5f) {
                lp.latch    = LatchState::Latched;  // slammed shut
                lp.velocity = 0.0f;
            } else {
                lp.velocity = -0.25f * lp.velocity;
            }
        } else if (lp.angle >= mp.openAngle) {
            lp.angle = mp.openAngle;
            if (lp.velocity > 7.0f) {
                // Thrown against its stop: the hinge takes it.
                float before = lp.damage;
                lp.damage += 0.06f;
                if (lp.damage >= crush_.partOff && before < crush_.partOff) pendingDetach_.push_back(static_cast<int>(pi));
            }
            lp.velocity = -0.3f * lp.velocity;
        }
    }
}

}  // namespace loco

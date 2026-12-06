#include "physics/SoftBag.h"

#include <algorithm>
#include <cmath>

namespace loco {

namespace {

constexpr int   kSubsteps   = 4;
constexpr int   kIterations = 4;
constexpr float kStatic     = 0.8f;  // friction on what it lies against (cloth on cloth)
constexpr float kKinetic    = 0.5f;
constexpr float kFeltMost   = 15.0f;  // m/s^2: the most of the trunk's speeding up a worn bag lags behind
// Off its place by more than kSlack, the strap draws it in harder the further it goes (all of the
// way past kSlack + kTaut) and takes up its speed outwards: a soft stop, not a hard one.
constexpr float kSlack      = 0.03f;
constexpr float kTaut       = 0.04f;

bool Finite(const glm::vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// The turn that best takes the rest shape onto the deformed one (the rotational part of A, by
// Mueller et al. 2016: a few turns towards it from the last one).
void ExtractRotation(const glm::mat3& a, glm::quat& q) {
    for (int i = 0; i < 12; ++i) {
        const glm::mat3 r     = glm::mat3_cast(q);
        const float     den   = std::abs(glm::dot(r[0], a[0]) + glm::dot(r[1], a[1]) + glm::dot(r[2], a[2])) + 1e-9f;
        const glm::vec3 omega = (glm::cross(r[0], a[0]) + glm::cross(r[1], a[1]) + glm::cross(r[2], a[2])) / den;
        const float     w     = glm::length(omega);
        if (w < 1e-7f) break;
        q = glm::normalize(glm::angleAxis(w, omega / w) * q);
    }
}

}  // namespace

void SoftBag::Setup(const SoftBagDesc& desc) {
    d_    = desc;
    d_.nx = std::max(2, d_.nx), d_.ny = std::max(2, d_.ny), d_.nz = std::max(2, d_.nz);
    rest_.clear();
    for (int z = 0; z < d_.nz; ++z)
        for (int y = 0; y < d_.ny; ++y)
            for (int x = 0; x < d_.nx; ++x) {
                const glm::vec3 u(static_cast<float>(x) / static_cast<float>(d_.nx - 1), static_cast<float>(y) / static_cast<float>(d_.ny - 1),
                                  static_cast<float>(z) / static_cast<float>(d_.nz - 1));
                rest_.push_back(-d_.half + 2.0f * d_.half * u);
            }
    x_.clear();
    prev_.clear();
}

void SoftBag::Lay(const Xform& pose, const std::vector<glm::vec3>& strapPath) {
    x_.resize(rest_.size());
    for (size_t i = 0; i < rest_.size(); ++i) x_[i] = pose.Apply(rest_[i]);
    prev_      = x_;
    com_       = pose.pos;
    rot_       = pose.rot;
    haveMoved_ = false;
    std::vector<glm::vec3> path = strapPath;
    if (path.size() < 2) {
        // Over the top of the bag, end to end, slack heaped in the middle.
        const glm::vec3 a = d_.sewn[0], b = d_.sewn[1];
        path = {pose.Apply(a), pose.Apply(glm::mix(a, b, 0.3f) + glm::vec3(0.0f, 0.12f, 0.0f)), pose.Apply(glm::mix(a, b, 0.5f) + glm::vec3(0.0f, 0.16f, 0.0f)),
                pose.Apply(glm::mix(a, b, 0.7f) + glm::vec3(0.0f, 0.12f, 0.0f)), pose.Apply(b)};
    }
    se::RopeSettings s;
    s.points     = 28;
    s.length     = d_.strapLength;
    s.thickness  = 0.004f;
    s.damping    = 3.0f;
    s.friction   = 0.6f;
    s.substeps   = 4;
    s.iterations = 8;
    s.maxFold    = 160.0f;
    strap_.Init(s, path);
    strap_.Pin(0, path.front());
    strap_.Pin(strap_.Count() - 1, path.back());
    deepest_ = outOfShape_ = 0.0f;
}

void SoftBag::Fit() {
    glm::vec3 c(0.0f);
    for (const glm::vec3& p : x_) c += p;
    c /= static_cast<float>(x_.size());
    glm::mat3 a(0.0f);
    for (size_t i = 0; i < x_.size(); ++i) a += glm::outerProduct(x_[i] - c, rest_[i]);
    com_ = c;
    ExtractRotation(a, rot_);
}

Xform SoftBag::Pose() const { return {com_, rot_}; }

glm::vec3 SoftBag::Deformed(const glm::vec3& local) const {
    if (x_.empty()) return local;
    // The lattice cell it is in (past the box: the outermost cell, carried on beyond it).
    const glm::vec3 u = (local + d_.half) / (2.0f * d_.half) * glm::vec3(d_.nx - 1, d_.ny - 1, d_.nz - 1);
    const int       ix = std::clamp(static_cast<int>(std::floor(u.x)), 0, d_.nx - 2);
    const int       iy = std::clamp(static_cast<int>(std::floor(u.y)), 0, d_.ny - 2);
    const int       iz = std::clamp(static_cast<int>(std::floor(u.z)), 0, d_.nz - 2);
    const glm::vec3 f  = u - glm::vec3(ix, iy, iz);
    glm::vec3       out(0.0f);
    for (int k = 0; k < 8; ++k) {
        const int   dx = k & 1, dy = (k >> 1) & 1, dz = (k >> 2) & 1;
        const float w  = (dx ? f.x : 1.0f - f.x) * (dy ? f.y : 1.0f - f.y) * (dz ? f.z : 1.0f - f.z);
        out += w * x_[static_cast<size_t>(Index(ix + dx, iy + dy, iz + dz))];
    }
    return out;
}

void SoftBag::PushOut(glm::vec3& p, const std::vector<se::RopeCapsule>& body, float floorY) {
    for (const se::RopeCapsule& c : body) {
        const glm::vec3 ab = c.b - c.a;
        const float     l2 = glm::dot(ab, ab);
        const glm::vec3 on = l2 > 1e-12f ? c.a + ab * std::clamp(glm::dot(p - c.a, ab) / l2, 0.0f, 1.0f) : c.a;
        const glm::vec3 d  = p - on;
        const float     r  = c.radius + d_.radius;
        const float     n  = glm::length(d);
        if (n >= r || n < 1e-6f) continue;
        deepest_ = std::max(deepest_, r - n);
        p        = on + d * (r / n);
    }
    if (p.y < floorY + d_.radius * 0.5f) p.y = floorY + d_.radius * 0.5f;
}

// Out of the capsules, and held by friction against them (Macklin et al. 2014: a slide since the
// step began shorter than kStatic times the push out is undone, a longer one cut by kKinetic times
// it), then out again (the slide undone may lie in a neighbour). Without it the duffel slid along
// the back to one side and round the flank.
void SoftBag::Collide(glm::vec3& p, const glm::vec3& was, const std::vector<se::RopeCapsule>& body, float floorY, bool friction) {
    const glm::vec3 before = p;
    PushOut(p, body, floorY);
    const glm::vec3 push  = p - before;
    const float     depth = glm::length(push);
    if (!friction || depth < 1e-7f) return;
    const glm::vec3 nrm   = push / depth;
    const glm::vec3 moved = p - was;
    const glm::vec3 slide = moved - nrm * glm::dot(moved, nrm);
    const float     sl    = glm::length(slide);
    if (sl < kStatic * depth) p -= slide;
    else if (sl > 1e-9f) p -= slide * std::min(kKinetic * depth / sl, 1.0f);
    const float deep = deepest_;
    PushOut(p, body, floorY);
    deepest_ = deep;
}

void SoftBag::Follow(float dt, const SoftBagHold& hold, const Xform& goal, float ease) {
    if (x_.empty()) Lay(goal);
    if (dt <= 0.0f) return;
    // Carried with the wearer's frame, and left behind by a share of how much more (or less) the
    // frame moved this step than the step before: its speeding up and slowing down, which a loose
    // thing on the back does not follow at once. (Put somewhere else, it is carried whole.)
    // What it feels is capped at kFeltMost: the strap and the back take the rest. (Uncapped, the
    // trunk thrown up at a jump's take-off or stopped at its landing, 400 m/s^2 for a tick, kicked
    // it 9 m/s off the back and the spring swung it 2 m out: the user saw it go wild.)
    const bool  jumped  = glm::length(glm::vec3(hold.moved[3])) > 1.0f;
    const float inertia = hold.still || jumped || !haveMoved_ ? 0.0f : 1.0f - std::clamp(hold.follow, 0.0f, 1.0f);
    const float felt    = kFeltMost * dt * dt;
    for (size_t i = 0; i < x_.size(); ++i) {
        const glm::vec3 now  = glm::vec3(hold.moved * glm::vec4(x_[i], 1.0f));
        const glm::vec3 was  = glm::vec3(lastMoved_ * glm::vec4(x_[i], 1.0f));
        glm::vec3       left = inertia * (now - was);
        const float     n    = glm::length(left);
        if (n > felt) left *= felt / n;
        x_[i]    = now - left;
        prev_[i] = glm::vec3(hold.moved * glm::vec4(prev_[i], 1.0f));
    }
    lastMoved_ = jumped ? glm::mat4(1.0f) : hold.moved;
    haveMoved_ = true;
    deepest_   = 0.0f;
    const float h     = dt / static_cast<float>(kSubsteps);
    const float omega = kTwoPi * std::max(hold.spring, 0.05f);
    // A spring and its damping as position steps: omega^2 h^2 of the way back each substep, the
    // speed kept by exp(-2 zeta omega h).
    const float pull = hold.still ? 1.0f : std::min(omega * omega * h * h, 1.0f);
    const float keep = hold.still ? 0.0f : std::exp(-2.0f * std::max(hold.damping, 0.0f) * omega * h);
    for (int s = 0; s < kSubsteps; ++s) {
        for (size_t i = 0; i < x_.size(); ++i) {
            const glm::vec3 v = (x_[i] - prev_[i]) * keep;
            prev_[i]          = x_[i];
            x_[i] += v + (goal.Apply(rest_[i]) - x_[i]) * pull;
            // Held near its place by the strap, softly (a hard stop jolted it).
            const glm::vec3 to  = x_[i] - goal.Apply(rest_[i]);
            const float     out = glm::length(to);
            if (out > kSlack) {
                const float     k   = std::min((out - kSlack) / kTaut, 1.0f);
                const glm::vec3 dir = to / out;
                x_[i] -= dir * ((out - kSlack) * 0.5f * k * k);
                const glm::vec3 vel  = x_[i] - prev_[i];
                const float     away = glm::dot(vel, dir);
                if (away > 0.0f) prev_[i] += dir * (away * 0.5f * k);
            }
        }
        for (int it = 0; it < kIterations; ++it) {
            // Back towards its shape, softly.
            Fit();
            for (size_t i = 0; i < x_.size(); ++i) x_[i] += d_.shape * (com_ + rot_ * rest_[i] - x_[i]);
            // (No friction while it is put on: led there, it would stick where it first touched.)
            for (size_t i = 0; i < x_.size(); ++i) Collide(x_[i], prev_[i], hold.body, hold.floorY, hold.friction && ease <= 0.0f);
        }
        // Led onto the back while it is put on.
        if (ease > 0.0f) {
            for (size_t i = 0; i < x_.size(); ++i) x_[i] = glm::mix(x_[i], goal.Apply(rest_[i]), std::min(ease, 1.0f));
        }
    }
    Fit();
    outOfShape_ = 0.0f;
    bool bad    = false;
    for (size_t i = 0; i < x_.size(); ++i) {
        outOfShape_ = std::max(outOfShape_, glm::distance(x_[i], com_ + rot_ * rest_[i]));
        bad         = bad || !Finite(x_[i]) || glm::distance(x_[i], goal.pos) > 4.0f;
    }
    if (bad) {
        ++resets_;
        Lay(goal);
    }
}

void SoftBag::SetStrap(const glm::vec3 sewn[2], float length) {
    d_.sewn[0]     = sewn[0];
    d_.sewn[1]     = sewn[1];
    d_.strapLength = length;
}

void SoftBag::Lie(float dt, const Xform& pose, float floorY) {
    if (x_.empty() || !Finite(pose.pos)) {
        Lay(pose);
        worn_.clear();
        wornTwist_.clear();
        return;
    }
    if (!worn_.empty()) {
        // Just taken off: the rope laid along the line it had worn, and let fall from there.
        const std::vector<glm::vec3> line = worn_;
        worn_.clear();
        if (line.size() >= 2) {
            float len = 0.0f;
            for (size_t i = 1; i < line.size(); ++i) len += glm::distance(line[i - 1], line[i]);
            d_.strapLength = std::max(len, 0.1f);
            const std::vector<glm::vec3> keep = x_, keepPrev = prev_;
            Lay(pose, line);
            x_ = keep, prev_ = keepPrev;
        }
    }
    for (size_t i = 0; i < x_.size(); ++i) x_[i] = prev_[i] = pose.Apply(rest_[i]);
    com_ = pose.pos;
    rot_ = pose.rot;
    // The strap lies on the bag: its body as two capsules along it, the top of it a little higher.
    const glm::vec3              e = glm::vec3(d_.half.x - d_.half.z, 0.0f, 0.0f);
    const float                  r = std::min(d_.half.y, d_.half.z);
    std::vector<se::RopeCapsule> body = {{pose.Apply(-e + glm::vec3(0.0f, d_.half.y - r, 0.0f)), pose.Apply(e + glm::vec3(0.0f, d_.half.y - r, 0.0f)), r},
                                         {pose.Apply(-e - glm::vec3(0.0f, d_.half.y - r, 0.0f)), pose.Apply(e - glm::vec3(0.0f, d_.half.y - r, 0.0f)), r}};
    StepStrap(dt, body, floorY);
}

void SoftBag::StepStrap(float dt, const std::vector<se::RopeCapsule>& body, float floorY) {
    if (!strap_.Ready()) return;
    strap_.Pin(0, SewnPoint(0));
    strap_.Pin(strap_.Count() - 1, SewnPoint(1));
    strap_.ClearHooks();
    strap_.SetFloor(floorY);
    strap_.Step(dt, body);
}

}  // namespace loco

#include "sim/MotionAudit.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

#include "sim/Simulation.h"

namespace loco {

namespace {

// Segment against one triangle, both faces. Returns the fraction along the segment or -1.
float SegmentTriangle(const glm::vec3& p, const glm::vec3& d, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
    glm::vec3 e1 = b - a, e2 = c - a, h = glm::cross(d, e2);
    float     det = glm::dot(e1, h);
    if (std::abs(det) < 1e-12f) return -1.0f;
    float     inv = 1.0f / det;
    glm::vec3 s   = p - a;
    float     u   = glm::dot(s, h) * inv;
    if (u < 0.0f || u > 1.0f) return -1.0f;
    glm::vec3 q = glm::cross(s, e1);
    float     v = glm::dot(d, q) * inv;
    if (v < 0.0f || u + v > 1.0f) return -1.0f;
    float t = glm::dot(e2, q) * inv;
    return t >= 0.0f && t <= 1.0f ? t : -1.0f;
}

// Triangles of one mesh in a uniform grid, rebuilt when the mesh changes (dents, broken glass).
struct TriGrid {
    static constexpr float kCell = 0.2f;
    glm::vec3              lo{0.0f};
    glm::ivec3             n{0};
    std::vector<std::vector<uint32_t>> cells;
    size_t                 indexCount = 0;
    double                 signature  = -1.0;

    static double Signature(const LiveMesh& m) {
        double s = 0.0;
        for (size_t i = 0; i < m.positions.size(); i += 61) s += m.positions[i].x + 2.0 * m.positions[i].y + 3.0 * m.positions[i].z;
        return s;
    }
    void Build(const LiveMesh& m) {
        indexCount = m.indices.size();
        signature  = Signature(m);
        cells.clear();
        n = glm::ivec3(0);
        if (m.positions.empty() || m.indices.size() < 3) return;
        glm::vec3 hi = lo = m.positions[0];
        for (const auto& p : m.positions) {
            lo = glm::min(lo, p);
            hi = glm::max(hi, p);
        }
        n = glm::ivec3(glm::floor((hi - lo) / kCell)) + 1;
        cells.assign(static_cast<size_t>(n.x) * n.y * n.z, {});
        for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            const glm::vec3& a = m.positions[m.indices[t]];
            const glm::vec3& b = m.positions[m.indices[t + 1]];
            const glm::vec3& c = m.positions[m.indices[t + 2]];
            glm::ivec3 c0 = Cell(glm::min(a, glm::min(b, c))), c1 = Cell(glm::max(a, glm::max(b, c)));
            for (int z = c0.z; z <= c1.z; ++z)
                for (int y = c0.y; y <= c1.y; ++y)
                    for (int x = c0.x; x <= c1.x; ++x) cells[Index(x, y, z)].push_back(static_cast<uint32_t>(t));
        }
    }
    glm::ivec3 Cell(const glm::vec3& p) const { return glm::clamp(glm::ivec3(glm::floor((p - lo) / kCell)), glm::ivec3(0), n - 1); }
    size_t     Index(int x, int y, int z) const { return (static_cast<size_t>(z) * n.y + y) * n.x + x; }

    // First crossing of the segment p0 -> p1, as a fraction, or -1.
    float Cross(const LiveMesh& m, const glm::vec3& p0, const glm::vec3& p1) const {
        if (cells.empty()) return -1.0f;
        glm::vec3 a = glm::min(p0, p1), b = glm::max(p0, p1);
        glm::vec3 hi = lo + glm::vec3(n) * kCell;
        if (a.x > hi.x || a.y > hi.y || a.z > hi.z || b.x < lo.x || b.y < lo.y || b.z < lo.z) return -1.0f;
        glm::ivec3 c0 = Cell(a), c1 = Cell(b);
        glm::vec3  d = p1 - p0;
        float      best = -1.0f;
        for (int z = c0.z; z <= c1.z; ++z)
            for (int y = c0.y; y <= c1.y; ++y)
                for (int x = c0.x; x <= c1.x; ++x) {
                    for (uint32_t t : cells[Index(x, y, z)]) {
                        float f = SegmentTriangle(p0, d, m.positions[m.indices[t]], m.positions[m.indices[t + 1]], m.positions[m.indices[t + 2]]);
                        if (f >= 0.0f && (best < 0.0f || f < best)) best = f;
                    }
                }
        return best;
    }
};

const char* StateName(const Character& c) { return ToString(c.State()); }

std::string Context(const Character& c) {
    std::string s = StateName(c);
    if (c.Action() != ActionKind::None) s += std::string("/") + ToString(c.Action());
    if (c.VehiclePhase() != CarPhase::None) s += std::string("/") + ToString(c.VehiclePhase());
    const auto& d = c.Debug();
    std::string clip = d.clipName;
    if (clip.empty()) {
        float top = 0.0f;
        for (const auto& b : d.blend) {
            if (b.second > top) {
                top  = b.second;
                clip = b.first;
            }
        }
    }
    if (!clip.empty()) s += " " + clip;
    if (c.Aiming()) s += " +aim";
    else if (c.Equipped() != WeaponKind::None) s += " +armed";
    if (c.Crouched()) s += " +crouch";
    return s;
}

}  // namespace

struct MotionAudit::Track {
    std::vector<Xform>     prev;
    std::vector<glm::vec3> w;
    glm::vec3              rootPos{0.0f}, rootVel{0.0f}, hipsPos{0.0f}, hipsVel{0.0f};
    int                    valid = 0;  // ticks of history behind the current one
    int                    cut   = -1;
    bool                   planted[2] = {false, false};
    float                  still = 0.0f;
    std::vector<int>       open;       // incidents still running
};

struct MotionAudit::CarGrids {
    std::unordered_map<const LiveMesh*, TriGrid> grids;
};

MotionAudit::MotionAudit() : grids_(std::make_unique<CarGrids>()) {}
MotionAudit::~MotionAudit() = default;

void MotionAudit::Begin(Simulation& sim, const std::string& scenario) {
    End();
    if (!sk_) {
        sk_ = &sim.Skel();
        body_.Build(*sk_);
        // The standing idle is the second rest pose: whatever overlaps there is how the model is built.
        if (const Clip* idle = sim.Anims().Get("idle")) {
            Pose               pose;
            std::vector<Xform> g;
            for (int i = 0; i < 8; ++i) {
                idle->Sample(idle->duration * static_cast<float>(i) / 8.0f, pose, *sk_);
                ComputeGlobals(*sk_, pose, g);
                body_.Calibrate(*sk_, g);
            }
        }
        const auto& m = sk_->Map();
        major_        = {m.hips};
        for (int b : m.spineChain) major_.push_back(b);
        for (int b : m.neckChain) major_.push_back(b);
        for (int s = 0; s < 2; ++s) {
            for (int b : {m.upperArm[s], m.lowerArm[s], m.thigh[s], m.calf[s]}) major_.push_back(b);
        }
    }
    scenario_ = scenario;
    time_     = 0.0f;
    tracks_.clear();
    scenarioSeconds_.push_back({scenario, 0.0f});
}

void MotionAudit::End() {
    for (auto& t : tracks_) t->open.clear();
    scenario_.clear();
}

void MotionAudit::Emit(Track& tr, const Character& c, FaultKind kind, int subject, float value, const glm::vec3& at, const std::string& what,
                       const char* detail) {
    if (!(value > LimitOf(kind))) return;
    for (int idx : tr.open) {
        AuditIncident& in = incidents_[static_cast<size_t>(idx)];
        if (in.kind != kind || in.subject != subject) continue;
        in.t1 = time_;
        if (value > in.peak) {
            in.peak    = value;
            in.tPeak   = time_;
            in.context = Context(c);
            in.pose    = c.Globals();
            in.at      = at;
            if (detail) in.detail = detail;
        }
        return;
    }
    if (incidents_.size() >= 20000) return;
    AuditIncident in;
    in.scenario  = scenario_;
    in.character = c.Id();
    in.kind      = kind;
    in.subject   = subject;
    in.what      = what.empty() ? body_.SubjectName(*sk_, kind, subject) : what;
    in.context   = Context(c);
    in.t0 = in.t1 = in.tPeak = time_;
    in.peak                  = value;
    in.pose                  = c.Globals();
    in.at                    = at;
    if (detail) in.detail = detail;
    tr.open.push_back(static_cast<int>(incidents_.size()));
    incidents_.push_back(std::move(in));
}

void MotionAudit::Sample(Simulation& sim, float dt) {
    if (scenario_.empty() || !sk_ || dt <= 0.0f) return;
    time_ += dt;
    seconds_ += dt;
    scenarioSeconds_.back().second += dt;
    auto& chars = sim.Characters();
    size_t count = allCharacters ? chars.size() : std::min<size_t>(1, chars.size());
    while (tracks_.size() < count) tracks_.push_back(std::make_unique<Track>());
    for (size_t i = 0; i < count; ++i) {
        Track& tr = *tracks_[i];
        // An incident that was not seen for a moment is over.
        tr.open.erase(std::remove_if(tr.open.begin(), tr.open.end(), [&](int idx) { return incidents_[static_cast<size_t>(idx)].t1 < time_ - 0.2f; }), tr.open.end());
        SampleCharacter(sim, *chars[i], tr, dt);
    }
    for (float at : snapshotTimes) {
        if (time_ >= at && time_ - dt < at && !chars.empty()) {
            char head[200];
            std::snprintf(head, sizeof(head), "#A pose %s t=%.2f %s\n", scenario_.c_str(), time_, Context(*chars[0]).c_str());
            snapshots_.push_back(head + AsciiPose(*sk_, chars[0]->Globals()));
        }
    }
}

void MotionAudit::SampleCharacter(Simulation& sim, Character& c, Track& tr, float dt) {
    const auto&               m = sk_->Map();
    const std::vector<Xform>& g = c.Globals();
    if (static_cast<int>(g.size()) != sk_->Count()) return;
    // A rag doll is the physics' business: nothing here applies, and the history ends.
    if (c.State() == BodyState::Ragdoll || c.State() == BodyState::Dead) {
        tr.valid = 0;
        return;
    }
    for (const auto& x : g) {
        if (!std::isfinite(x.pos.x + x.pos.y + x.pos.z + x.rot.w + x.rot.x + x.rot.y + x.rot.z)) {
            Emit(tr, c, FaultKind::BadNumber, 0, 1.0f, glm::vec3(0.0f), "pose");
            tr.valid = 0;
            return;
        }
    }
    const Xform W = c.World();
    // Moved by hand (a test teleport, a reset): what came before does not compare.
    if (tr.valid > 0 && glm::length(W.pos - tr.rootPos - tr.rootVel * dt) > 0.6f) tr.valid = 0;
    if (tr.cut != c.Cut()) {
        tr.cut   = c.Cut();
        tr.valid = 0;
    }
    if (tr.prev.size() != g.size()) {
        tr.prev = g;
        tr.w.assign(g.size(), glm::vec3(0.0f));
        tr.valid = 0;
    }
    const bool inCar = c.State() == BodyState::Vehicle;

    // --- Pops -----------------------------------------------------------------------------
    if (tr.valid >= 1) {
        for (int b : major_) {
            glm::vec3 w = QuatToScaledAxis(g[static_cast<size_t>(b)].rot * glm::conjugate(tr.prev[static_cast<size_t>(b)].rot)) / dt;
            if (tr.valid >= 2) Emit(tr, c, FaultKind::Pop, b, glm::length(w - tr.w[static_cast<size_t>(b)]) / dt, g[static_cast<size_t>(b)].pos);
            tr.w[static_cast<size_t>(b)] = w;
        }
        glm::vec3 hv = (g[static_cast<size_t>(m.hips)].pos - tr.hipsPos) / dt;
        glm::vec3 rv = (W.pos - tr.rootPos) / dt;
        if (tr.valid >= 2) {
            Emit(tr, c, FaultKind::HipsJerk, m.hips, glm::length(hv - tr.hipsVel) / dt, g[static_cast<size_t>(m.hips)].pos);
            // Horizontal only: a jump and a landing are honest vertical jolts. In a car the
            // body goes where the car goes, crash included.
            if (!inCar) Emit(tr, c, FaultKind::RootJerk, sk_->Root(), glm::length(Flatten(rv - tr.rootVel)) / dt, glm::vec3(0.0f), "root");
        }
        tr.hipsVel = hv;
        tr.rootVel = rv;
    }
    tr.hipsPos = g[static_cast<size_t>(m.hips)].pos;
    tr.rootPos = W.pos;
    tr.prev    = g;
    ++tr.valid;

    // --- The pose itself ------------------------------------------------------------------
    faults_.clear();
    CheckPose(*sk_, body_, g, faults_);
    for (const auto& f : faults_) Emit(tr, c, f.kind, f.subject, f.value, f.at);

    // --- Feet, hands, seat: what the character measured about itself ------------------------
    const auto& met = c.Metrics();
    const bool  settled = tr.valid >= 4;  // the character's own measures need a few ticks after a cut
    const bool  walking = settled && c.State() == BodyState::Locomotion && c.Mover().Grounded();
    static const char* footName[2] = {"foot_l", "foot_r"};
    static const char* handName[2] = {"hand_l", "hand_r"};
    for (int s = 0; s < 2 && settled; ++s) {
        glm::vec3 fp = g[static_cast<size_t>(m.foot[s])].pos;
        if (met.footPlanted[s]) {
            // Planted on the tick before too: the tick a foot lands is a heel strike, not a slide.
            if (tr.planted[s]) Emit(tr, c, FaultKind::FootSlide, s, met.footSlide[s], fp, footName[s]);
            Emit(tr, c, FaultKind::FootFloat, s, met.footError[s], fp, footName[s]);
        }
        Emit(tr, c, FaultKind::FootSink, s, -met.footError[s], fp, footName[s]);
        Emit(tr, c, FaultKind::HandMiss, s, std::max(met.handError[s], met.itemGap[s]), g[static_cast<size_t>(m.hand[s])].pos, handName[s]);
    }
    for (int s = 0; s < 2; ++s) tr.planted[s] = settled && met.footPlanted[s];
    if (settled) Emit(tr, c, FaultKind::HandMiss, 2, met.gripError, g[static_cast<size_t>(m.hand[kRight])].pos, "weapon grip");
    if (settled) Emit(tr, c, FaultKind::HandMiss, 3, met.carHandError, g[static_cast<size_t>(m.hand[kLeft])].pos, "door handle");
    if (settled) Emit(tr, c, FaultKind::HandMiss, 4, met.carWheelError, g[static_cast<size_t>(m.hand[kLeft])].pos, "steering wheel");
    if (settled) Emit(tr, c, FaultKind::SeatMiss, 0, met.carSeatError, g[static_cast<size_t>(m.hips)].pos, "hips");
    if (walking) Emit(tr, c, FaultKind::Skate, 0, met.speedError, glm::vec3(0.0f), "legs vs body");

    // --- Balance: standing still, the weight has to be over the feet -------------------------
    if (walking && glm::length(Flatten(c.Velocity())) < 0.1f && c.Action() == ActionKind::None) tr.still += dt;
    else tr.still = 0.0f;
    if (tr.still > 0.5f) {
        glm::vec3 com = CentreOfMass(*sk_, g);
        glm::vec3 f[2];
        for (int s = 0; s < 2; ++s) {
            f[s] = g[static_cast<size_t>(m.foot[s])].pos;
            if (m.toe[s] >= 0) f[s] = (f[s] + g[static_cast<size_t>(m.toe[s])].pos) * 0.5f;
        }
        float d = SegmentDistance(Flatten(com), Flatten(com), Flatten(f[0]), Flatten(f[1]));
        Emit(tr, c, FaultKind::Balance, 0, d - 0.10f, com, "centre of mass");
    }

    // --- Limbs through things -----------------------------------------------------------------
    LimbsAgainstWorld(sim, c, tr);
    for (auto& car : sim.Cars()) {
        if (glm::distance(W.pos, car->vehicle.Origin().pos) < 5.0f) LimbsAgainstCar(*car, c, tr);
    }
}

namespace {
// The bones of a limb as a segment in the world, pulled in at the ends: a hand on a handle and a
// foot on the floor touch what they touch.
bool LimbSegment(const BodyModel& body, int capsule, const std::vector<Xform>& g, const Xform& W, bool isForeArm, glm::vec3& p0, glm::vec3& p1) {
    if (capsule < 0) return false;
    body.Ends(capsule, g, p0, p1);
    float len = glm::distance(p0, p1);
    float cut0 = 0.03f, cut1 = isForeArm ? 0.08f : 0.05f;
    if (len < cut0 + cut1 + 0.05f) return false;
    glm::vec3 d = (p1 - p0) / len;
    p0 = W.Apply(p0 + d * cut0);
    p1 = W.Apply(p1 - d * cut1);
    return true;
}
}  // namespace

void MotionAudit::LimbsAgainstWorld(Simulation& sim, Character& c, Track& tr) {
    const Xform W = c.World();
    const auto& g = c.Globals();
    int limbs[] = {body_.trunk[0], body_.trunk[1], body_.upperArm[0], body_.upperArm[1], body_.foreArm[0], body_.foreArm[1],
                   body_.thigh[0], body_.thigh[1], body_.shin[0],     body_.shin[1]};
    for (int cap : limbs) {
        glm::vec3 p0, p1;
        if (!LimbSegment(body_, cap, g, W, cap == body_.foreArm[0] || cap == body_.foreArm[1], p0, p1)) continue;
        RayHit hit;
        if (!sim.Physics().Raycast(p0, p1, hit, Layer::Static | Layer::Prop)) continue;
        float depth = (1.0f - hit.fraction) * glm::distance(p0, p1);
        Emit(tr, c, FaultKind::WorldHit, cap + (hit.tag.kind == BodyKind::Prop ? 1000 : 0), depth, W.Inverse().Apply(hit.point),
             body_.capsules[static_cast<size_t>(cap)].name + (hit.tag.kind == BodyKind::Prop ? " > prop" : " > level"));
    }
}

void MotionAudit::LimbsAgainstCar(Car& car, Character& c, Track& tr) {
    const Xform W = c.World();
    const auto& g = c.Globals();
    int limbs[] = {body_.head,    body_.trunk[0], body_.trunk[1], body_.upperArm[0], body_.upperArm[1], body_.foreArm[0],
                   body_.foreArm[1], body_.thigh[0], body_.thigh[1], body_.shin[0],     body_.shin[1]};
    glm::vec3 p0[16], p1[16];
    bool      use[16] = {};
    int       n = 0;
    for (int cap : limbs) {
        use[n] = LimbSegment(body_, cap, g, W, cap == body_.foreArm[0] || cap == body_.foreArm[1], p0[n], p1[n]);
        ++n;
    }
    const auto& model = *car.model;
    auto&       parts = car.body.Parts();
    for (size_t p = 0; p < model.parts.size() && p < parts.size(); ++p) {
        if (model.parts[p].kind == PartKind::SteeringWheel) continue;  // held
        glm::mat4 inv = glm::inverse(car.PartMatrix(static_cast<int>(p)));
        for (int i = 0; i < n; ++i) {
            if (!use[i]) continue;
            glm::vec3 a = glm::vec3(inv * glm::vec4(p0[i], 1.0f)), b = glm::vec3(inv * glm::vec4(p1[i], 1.0f));
            float     best = -1.0f;
            for (const LiveMesh& mesh : parts[p].meshes) {
                if (mesh.indices.size() < 3) continue;
                TriGrid& grid = grids_->grids[&mesh];
                if (grid.indexCount != mesh.indices.size() || grid.signature != TriGrid::Signature(mesh)) grid.Build(mesh);
                float f = grid.Cross(mesh, a, b);
                if (f >= 0.0f && (best < 0.0f || f < best)) best = f;
            }
            if (best < 0.0f) continue;
            // The limb may be going in or coming out of the surface: the shorter side is the claim.
            float     depth = std::min(best, 1.0f - best) * glm::distance(p0[i], p1[i]);
            glm::vec3 world = glm::mix(p0[i], p1[i], best);
            glm::vec3 inCar = car.vehicle.ToCar(world);
            char      detail[96];
            std::snprintf(detail, sizeof(detail), "car xyz %.2f %.2f %.2f", inCar.x, inCar.y, inCar.z);
            Emit(tr, c, FaultKind::CarHit, limbs[i] * 4096 + car.index * 256 + static_cast<int>(p), depth, W.Inverse().Apply(world),
                 body_.capsules[static_cast<size_t>(limbs[i])].name + " > " + car.def.model + ":" + model.parts[p].name, detail);
        }
    }
}

// ------------------------------------------------------------------------------------------
void MotionAudit::Print(int top, int ascii) const {
    std::printf("#A ==== motion audit: %.0f s of motion in %zu scenarios, %zu incidents\n", seconds_, scenarioSeconds_.size(), incidents_.size());
    if (incidents_.empty()) return;

    // By kind.
    struct Row {
        int                n = 0;
        float              seconds = 0.0f;
        const AuditIncident* worst = nullptr;
        std::map<std::string, int> scenarios;
    };
    Row rows[static_cast<int>(FaultKind::Count)];
    for (const auto& in : incidents_) {
        Row& r = rows[static_cast<int>(in.kind)];
        ++r.n;
        r.seconds += in.Duration();
        ++r.scenarios[in.scenario];
        if (!r.worst || in.peak > r.worst->peak) r.worst = &in;
    }
    std::printf("#A %-11s %5s %4s %7s %9s %7s  %s\n", "kind", "n", "scen", "seconds", "worst", "limit", "worst case");
    for (int k = 0; k < static_cast<int>(FaultKind::Count); ++k) {
        const Row& r = rows[k];
        if (!r.n) continue;
        FaultKind kind = static_cast<FaultKind>(k);
        std::printf("#A %-11s %5d %4zu %7.1f %9.3g %7.3g  %s @%.2f %s | %s\n", ToString(kind), r.n, r.scenarios.size(), r.seconds, r.worst->peak, LimitOf(kind),
                    r.worst->scenario.c_str(), r.worst->tPeak, r.worst->what.c_str(), r.worst->context.c_str());
    }

    // Worst scenarios.
    std::map<std::string, std::pair<float, int>> perScenario;
    for (const auto& in : incidents_) {
        perScenario[in.scenario].first += in.Score();
        ++perScenario[in.scenario].second;
    }
    std::vector<std::pair<float, std::string>> order;
    for (const auto& s : perScenario) order.push_back({s.second.first, s.first});
    std::sort(order.rbegin(), order.rend());
    std::printf("#A --- scenarios by score (score, incidents)\n#A ");
    for (size_t i = 0; i < order.size() && i < 14; ++i) std::printf("%s %.0f/%d  ", order[i].second.c_str(), order[i].first, perScenario[order[i].second].second);
    std::printf("\n");

    // Worst incidents. The same fault on the same subject in the same state repeats across
    // scenarios: listed once, with how often.
    std::vector<const AuditIncident*> sorted;
    for (const auto& in : incidents_) sorted.push_back(&in);
    std::sort(sorted.begin(), sorted.end(), [](const AuditIncident* a, const AuditIncident* b) { return a->Score() > b->Score(); });
    std::map<std::string, int> seen;
    // (left and right, and one car model or another, are the same finding)
    auto key = [](const AuditIncident& in) {
        std::string what = in.what;
        for (const char* side : {"_l", "_r"}) {
            for (size_t p = what.find(side); p != std::string::npos; p = what.find(side, p + 2)) what[p + 1] = '*';
        }
        size_t arrow = what.find("> "), colon = what.find(':');
        if (arrow != std::string::npos && colon != std::string::npos && colon > arrow) what.erase(arrow + 2, colon - arrow - 1);
        return std::string(ToString(in.kind)) + "|" + what + "|" + in.context.substr(0, in.context.find(' '));
    };
    for (const auto* in : sorted) ++seen[key(*in)];
    std::printf("#A --- top incidents (x = peak / limit; rep = same fault, subject and state elsewhere)\n");
    std::printf("#A %2s %5s %-11s %8s %-6s %5s %4s  %s\n", "#", "x", "kind", "peak", "unit", "dur", "rep", "what | scenario @t | context");
    std::map<std::string, bool> printed;
    int shown = 0;
    for (const auto* in : sorted) {
        if (shown >= top) break;
        std::string k = key(*in);
        if (printed[k]) continue;
        printed[k] = true;
        ++shown;
        std::printf("#A %2d %5.1f %-11s %8.3g %-6s %5.2f %4d  %s | %s @%.2f | %s\n", shown, in->peak / LimitOf(in->kind), ToString(in->kind), in->peak, UnitOf(in->kind),
                    in->Duration(), seen[k], in->what.c_str(), in->scenario.c_str(), in->tPeak, in->context.c_str());
        if (!in->detail.empty()) std::printf("#A      %s\n", in->detail.c_str());
        if (shown <= ascii && !in->pose.empty()) {
            std::fputs(AsciiPose(*sk_, in->pose, {{in->at, 'X'}}).c_str(), stdout);
        }
    }
    for (const auto& s : snapshots_) std::fputs(s.c_str(), stdout);
}

}  // namespace loco

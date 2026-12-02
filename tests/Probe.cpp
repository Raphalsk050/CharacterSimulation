// Probe - ad-hoc numeric dumps used while tuning (not assertions).
//   loco_tests probe move <marker> [seconds]     player position/state while holding forward
//   loco_tests probe clip <slot>                 per-frame foot data of an animset slot
#include "engine/resources/ModelData.h"
#include <algorithm>
#include <cstring>

#include "anim/ClipImporter.h"
#include "BlendAudit.h"
#include "TestKit.h"

using namespace kit;

namespace {

// A joint's turn off its bind pose, in its parent's frame, split into the twist about `along` (in the
// joint's own bind frame) and the swing, degrees: as weapon_draw_holster measures the arm.
// How far a joint turned about its own length between two of its parent-relative rotations, degrees
// (`alongLocal`: the bone's length in its own frame). For a tick's turn: small, so it has one meaning.
float TwistStep(const glm::quat& before, const glm::quat& after, const glm::vec3& alongLocal) {
    glm::quat d = glm::normalize(glm::conjugate(before) * after);
    if (d.w < 0.0f) d = -d;
    return Degrees(std::abs(2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), glm::normalize(alongLocal)), d.w)));
}

void ArmTwistSwing(const Skeleton& sk, const std::vector<Xform>& g, int joint, const glm::vec3& along, float& tw, float& sw) {
    const int       parent = sk[joint].parent;
    const glm::quat rel    = glm::conjugate(g[static_cast<size_t>(parent)].rot) * g[static_cast<size_t>(joint)].rot;
    const glm::quat bind   = glm::conjugate(sk[parent].bindGlobal.rot) * sk[joint].bindGlobal.rot;
    glm::quat       d      = glm::normalize(glm::conjugate(bind) * rel);
    if (d.w < 0.0f) d = -d;
    const glm::vec3 a = glm::normalize(along);
    const float     t = 2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), a), d.w);
    tw                = Degrees(std::abs(WrapAngle(t)));
    sw                = Degrees(2.0f * std::acos(std::clamp(std::abs(glm::normalize(d * glm::conjugate(glm::angleAxis(t, a))).w), 0.0f, 1.0f)));
}

void PrintHand(const Skeleton& sk, const std::vector<Xform>& g, const std::vector<Xform>* authored, int side) {
    static const char* names[5] = {"thumb", "index", "middle", "ring", "pinky"};
    std::printf("##   %s bend MCP/PIP/DIP [clip]:", side == kLeft ? "left " : "right");
    for (int f = 0; f < 5; ++f) {
        float v[3], a[3] = {};
        FingerBends(sk, g, side, f, v);
        if (authored) FingerBends(sk, *authored, side, f, a);
        std::printf("  %s %.0f/%.0f/%.0f [%.0f/%.0f/%.0f]", names[f], v[0], v[1], v[2], a[0], a[1], a[2]);
    }
    std::printf("\n");
}

struct Span {
    glm::vec3 lo{1e9f}, hi{-1e9f};
    void      Add(const glm::vec3& v) { lo = glm::min(lo, v), hi = glm::max(hi, v); }
    glm::vec3 Size() const { return hi - lo; }
};

// loco_tests probe weapon x: where each Lyra clip puts the weapon (its weapon_r socket) in the
// right hand, against the aim clip, and where the left hand is on it.
int WeaponProbe() {
    const std::string dir = std::string(LOCO_ASSETS_DIR) + "/packs/lyra/";
    // How far the gun itself turns over each run, as authored.
    for (const char* w : {"Rifle", "Pistol"})
        for (const char* name : {"Jog_Fwd", "Jog_Bwd", "Jog_Left", "Jog_Right"}) {
            auto                   f = AnimFile::Open(dir + "MM_" + w + "_" + name + ".FBX");
            std::vector<glm::quat> q;
            Xform                  x;
            for (float t = 0.0f; f && t < 1.0f; t += 1.0f / 60.0f)
                if (f->NodeRelative("weapon_r", "root", t, x)) q.push_back(x.rot);
            float most = 0.0f;
            for (const auto& a : q)
                for (const auto& b : q) most = std::max(most, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(a, b))))));
            std::printf("## %-6s %-10s gun turns %.1f deg over it (%d samples)\n", w, name, most, static_cast<int>(q.size()));
        }
    for (const char* w : {"Rifle", "Pistol"}) {
        glm::quat ads = kQuatIdentity;
        for (const char* name : {"Idle_ADS", "Idle_Hipfire", "Crouch_Idle", "Jog_Fwd", "Walk_Fwd", "Crouch_Walk_Fwd", "Idle_ADS_AO_CU", "Idle_ADS_AO_CD"}) {
            const std::string file = dir + "MM_" + w + "_" + name + ".FBX";
            auto              f    = AnimFile::Open(file);
            Xform             in, left;
            if (!f || !f->NodeRelative("weapon_r", "hand_r", 0.0f, in) || !f->NodeRelative("hand_l", "weapon_r", 0.0f, left)) {
                std::printf("## %-6s %-16s no weapon_r\n", w, name);
                continue;
            }
            if (std::string(name) == "Idle_ADS") ads = in.rot;
            float worst = 0.0f;
            for (float t = 0.0f; t < 1.2f; t += 0.1f) {
                Xform a;
                if (f->NodeRelative("weapon_r", "hand_r", t, a)) worst = std::max(worst, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(a.rot, in.rot))))));
            }
            std::printf("## %-6s %-16s weapon in hand: pos %6.2f %6.2f %6.2f  turned %5.1f deg from ADS (moves %4.1f deg in the clip) | left hand on it %6.2f %6.2f %6.2f\n", w, name, in.pos.x, in.pos.y, in.pos.z,
                        Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(ads, in.rot))))), worst, left.pos.x, left.pos.y, left.pos.z);
        }
    }
    return 0;
}

// loco_tests probe sway: what each armed walk clip moves (character space), and the aim offsets.
int SwayProbe(Simulation& sim) {
    sim.Reset();
    const Skeleton& sk = sim.Player().Rig();
    const auto&     m  = sk.Map();
    for (const char* w : {"rifle", "pistol"}) {
        for (const char* set : {"walk", "crouch_walk", "carry_run"}) {
            for (const char* d : {"f", "b", "l", "r"}) {
                const std::string slot = std::string(w) + "_" + set + (std::string(set) == "carry_run" && *d == 'f' ? "" : std::string("_") + d);
                const Clip*       c    = sim.Anims().Get(slot.c_str());
                if (!c) {
                    std::printf("## %s: missing\n", slot.c_str());
                    continue;
                }
                std::vector<glm::quat> chest, hips, clav[2];
                Span                   hand[2], shoulder[2];
                Pose                   p;
                std::vector<Xform>     g;
                for (int i = 0; i < 64; ++i) {
                    c->Sample(c->duration * i / 64.0f, p, sk);
                    ComputeGlobals(sk, p, g);
                    chest.push_back(g[m.chest].rot);
                    hips.push_back(g[m.hips].rot);
                    for (int s = 0; s < 2; ++s) {
                        clav[s].push_back(p.local[m.clavicle[s]].rot);
                        hand[s].Add(g[m.hand[s]].pos - g[m.hips].pos);
                        shoulder[s].Add(g[m.upperArm[s]].pos - g[m.hips].pos);
                    }
                }
                auto range = [](const std::vector<glm::quat>& q) {
                    float most = 0.0f;
                    for (const auto& a : q)
                        for (const auto& b : q) most = std::max(most, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(a, b))))));
                    return most;
                };
                std::printf("## %-20s speed %.2f stride %.2f dur %.2f | chest %.1f hips %.1f clav %.1f %.1f deg | hand %.1f %.1f cm shoulder %.1f %.1f cm\n", slot.c_str(), c->speed, c->strideTime, c->duration,
                            range(chest), range(hips), range(clav[0]), range(clav[1]), glm::length(hand[0].Size()) * 100, glm::length(hand[1].Size()) * 100, glm::length(shoulder[0].Size()) * 100,
                            glm::length(shoulder[1].Size()) * 100);
            }
        }
        for (const char* p9 : {"cc", "lu", "cu", "ru", "lc", "rc", "ld", "cd", "rd"}) {
            const std::string slot = std::string(w) + (std::string(p9) == "cu" ? "_aim_up" : std::string(p9) == "cd" ? "_aim_down" : std::string("_ao_") + p9);
            const Clip*       c    = sim.Anims().Get(slot.c_str());
            if (!c) {
                std::printf("## %s: missing\n", slot.c_str());
                continue;
            }
            Pose               p;
            std::vector<Xform> g;
            c->Sample(0.0f, p, sk);
            ComputeGlobals(sk, p, g);
            const glm::quat cr  = g[m.chest].rot * glm::conjugate(sk[m.chest].bindGlobal.rot);
            const glm::vec3 fwd = cr * glm::vec3(0, 0, 1);
            const glm::vec3 gun = glm::normalize(g[m.hand[kLeft]].pos - g[m.hand[kRight]].pos);
            std::printf("## %-18s chest yaw %.0f pitch %.0f | hands line yaw %.0f pitch %.0f\n", slot.c_str(), Degrees(std::atan2(fwd.x, fwd.z)), Degrees(std::asin(std::clamp(fwd.y, -1.0f, 1.0f))),
                        Degrees(std::atan2(gun.x, gun.z)), Degrees(std::asin(std::clamp(gun.y, -1.0f, 1.0f))));
        }
    }
    return 0;
}

// The model's vertices at the pose, in character space, with the bone each mostly follows.
struct SkinPoint {
    glm::vec3 pos;
    int       bone;
};
std::vector<SkinPoint> SkinnedPoints(Simulation& sim) {
    const Character&       p    = sim.Player();
    const Skeleton&        sk   = p.Rig();
    const auto             data = sim.ModelData();
    const int              hips = sk.Map().hips;
    const glm::mat4        bindHips = glm::translate(glm::mat4(1.0f), sk[hips].bindGlobal.pos) * glm::mat4_cast(sk[hips].bindGlobal.rot);
    const glm::mat4        toChar   = bindHips * glm::scale(glm::mat4(1.0f), glm::vec3(sk.BindScale())) * data->Bones[static_cast<size_t>(hips)].OffsetMatrix;
    std::vector<SkinPoint> out;
    for (const auto& sub : data->SubMeshes) {
        for (const auto& v : sub.Vertices) {
            const glm::vec3 bind = glm::vec3(toChar * glm::vec4(v.Position, 1.0f));
            glm::vec3       at(0.0f);
            int             main = 0;
            float           most = 0.0f, total = 0.0f;
            for (int i = 0; i < 4; ++i) {
                const int b = v.BoneIds[i];
                if (b < 0 || b >= sk.Count()) continue;
                const Xform move = p.Globals()[static_cast<size_t>(b)] * sk[b].bindGlobal.Inverse();
                at += move.Apply(bind) * v.BoneWeights[i];
                total += v.BoneWeights[i];
                if (v.BoneWeights[i] > most) most = v.BoneWeights[i], main = b;
            }
            out.push_back({total > 0.0f ? at / total : bind, main});  // every vertex, so that triangle indices hold
        }
    }
    return out;
}

// The same with the model's triangles (indices into points), every sub-mesh after the other.
struct SkinMesh {
    std::vector<SkinPoint> points;
    std::vector<uint32_t>  triangles;
};
SkinMesh SkinnedMesh(Simulation& sim) {
    SkinMesh out;
    out.points        = SkinnedPoints(sim);
    const auto data   = sim.ModelData();
    uint32_t   offset = 0;
    for (const auto& sub : data->SubMeshes) {
        for (uint32_t i : sub.Indices) out.triangles.push_back(offset + i);
        offset += static_cast<uint32_t>(sub.Vertices.size());
    }
    return out;
}

// The butt plate of a long gun against the skin of the shoulder it is put into.
// Points on the plate's back face (weapon frame: 5 rows top to bottom, 3 columns from the gun's
// right to its left); for each, the skin of the trunk and the right shoulder and upper arm that
// lies within 12 mm of the gun's axis through that point. gap > 0: the plate stands that far in
// front of the skin; < 0: it is that far into the body; no skin on the line: off the body.
struct StockContact {
    float gap[5][3];
    bool  on[5][3];
    int   centreBone = -1;
    float centreGap  = 0.0f;
    bool  centreOn   = false;
    int   touching = 0, off = 0;   // within 12 mm of the skin / with no skin behind
    float worstGap = 0.0f, worstIn = 0.0f, medianGap = 0.0f;
};

StockContact MeasureStock(Simulation& sim, const Character& p, const Xform& weapon, WeaponModel model) {
    StockContact out{};
    const auto& sk = p.Rig();
    const auto& m  = sk.Map();
    // The plate: the rubber block at the back end.
    glm::vec3 lo(1e9f), hi(-1e9f);
    for (const WeaponShape& s : Weapons::Look(model).shapes) {
        if (s.mat != WeaponMat::Rubber || s.kind != WeaponShape::Block) continue;
        for (const glm::vec2& q : s.outline) {
            if (q.x > -0.39f) continue;
            lo = glm::min(lo, glm::vec3(s.x - s.halfWidth, q.y, q.x));
            hi = glm::max(hi, glm::vec3(s.x + s.halfWidth, q.y, q.x));
        }
    }
    if (lo.x > hi.x) return out;
    // The skin in the weapon's frame; the triangles of the trunk, the right shoulder and arm.
    const int              base = m.spineChain.empty() ? m.chest : m.spineChain.front();
    const SkinMesh         mesh = SkinnedMesh(sim);
    const Xform            inv  = weapon.Inverse() * p.World();
    std::vector<glm::vec3> pts(mesh.points.size());
    std::vector<char>      ok(mesh.points.size());
    for (size_t i = 0; i < pts.size(); ++i) {
        const int b = mesh.points[i].bone;
        pts[i]      = inv.Apply(mesh.points[i].pos);
        ok[i]       = sk.IsDescendant(b, base) && !sk.IsDescendant(b, m.neck) && !sk.IsDescendant(b, m.clavicle[kLeft]) && !sk.IsDescendant(b, m.lowerArm[kRight]);
    }
    std::vector<uint32_t> tris;
    for (size_t t = 0; t + 2 < mesh.triangles.size(); t += 3) {
        if (ok[mesh.triangles[t]] && ok[mesh.triangles[t + 1]] && ok[mesh.triangles[t + 2]]) tris.insert(tris.end(), {mesh.triangles[t], mesh.triangles[t + 1], mesh.triangles[t + 2]});
    }
    auto probe = [&](const glm::vec3& local, float& gap, int* nearestBone) {
        const glm::vec2 at(local.x, local.y);
        float           front = -1e9f;
        FrontAlongZ(pts, tris, &at, 1, local.z - 0.25f, local.z + 0.25f, &front);
        if (front < -1e8f) return false;
        gap = local.z - front;
        if (nearestBone) {
            // The bone of the skin vertex nearest to where the line meets it.
            float best = 1e9f;
            for (size_t i = 0; i < pts.size(); ++i) {
                if (!ok[i]) continue;
                const float d = glm::distance(pts[i], glm::vec3(at, front));
                if (d < best) best = d, *nearestBone = mesh.points[i].bone;
            }
        }
        return true;
    };
    for (int r = 0; r < 5; ++r) {
        for (int c = 0; c < 3; ++c) {
            const glm::vec3 local(hi.x - (hi.x - lo.x) * (0.15f + 0.35f * static_cast<float>(c)), hi.y - 0.008f - (hi.y - lo.y - 0.016f) * static_cast<float>(r) / 4.0f, lo.z);
            float g = 0.0f;
            out.on[r][2 - c] = probe(local, g, nullptr);  // column 0 = the gun's right (-x)
            out.gap[r][2 - c] = g;
            if (!out.on[r][2 - c]) {
                ++out.off;
                continue;
            }
            if (std::abs(g) <= 0.012f) ++out.touching;
            out.worstGap = std::max(out.worstGap, g);
            out.worstIn  = std::max(out.worstIn, -g);
        }
    }
    out.centreOn = probe({0.0f, 0.5f * (lo.y + hi.y), lo.z}, out.centreGap, &out.centreBone);
    std::vector<float> gaps;
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 3; ++c)
            if (out.on[r][c]) gaps.push_back(out.gap[r][c]);
    if (!gaps.empty()) {
        std::sort(gaps.begin(), gaps.end());
        out.medianGap = gaps[gaps.size() / 2];
    }
    return out;
}

// loco_tests probe stock [model]: each long gun aimed standing, crouched, walking, up and down,
// and how its butt plate meets the shoulder (see MeasureStock).
int StockProbe(Simulation& sim, const std::string& only) {
    struct Case {
        const char* name;
        bool        crouch;
        float       move, pitch;
    };
    const Case cases[] = {{"stand", false, 0.0f, 0.0f}, {"crouch", true, 0.0f, 0.0f}, {"walk", false, 1.0f, 0.0f}, {"aim up", false, 0.0f, 45.0f}, {"aim down", false, 0.0f, -40.0f}};
    const SkinPatch& patch = sim.Player().Rig().ShoulderSkin(kRight);
    std::printf("## right shoulder skin the plate is fitted to: %zu vertices, %zu triangles\n", patch.vertices.size(), patch.triangles.size() / 3);
    for (WeaponModel model : Weapons::All()) {
        if (PropLibrary::Weapon(model).weapon.kind != WeaponKind::Rifle) continue;
        if (!only.empty() && only != "all" && only != Weapons::Id(model)) continue;
        for (const Case& cs : cases) {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Run(sim, 0.3f, nullptr);
            Character& p = sim.Player();
            sim.GiveWeapon(p, model, true);
            Run(sim, 1.2f, nullptr);
            Run(sim, 1.6f, [&](float t) {
                PlayerControls k = Move(cs.move);
                k.walk           = true;
                k.aim            = true;
                k.crouch         = cs.crouch;
                k.lookPitch      = t < 0.5f ? Radians(cs.pitch * 2.0f) * kDt : 0.0f;
                return k;
            });
            const int prop = p.WeaponProp(WeaponKind::Rifle);
            if (prop < 0) {
                std::printf("## %s %s: no rifle in hand\n", Weapons::Id(model), cs.name);
                continue;
            }
            const Xform        w  = sim.Physics().GetPose(sim.Props()[prop].body);
            const StockContact sc = MeasureStock(sim, p, w, model);
            const auto&        m  = p.Rig().Map();
            // Where the plate's middle is from the right shoulder joint, in the chest's axes (cm:
            // + towards the body's left, up, ahead).
            const glm::quat chestQ = p.Globals()[m.chest].rot * glm::conjugate(p.Rig()[m.chest].bindGlobal.rot);
            const glm::vec3 butt   = p.World().Inverse().Apply(w.Apply(PropLibrary::Weapon(model).weapon.butt));
            const glm::vec3 rel    = glm::conjugate(chestQ) * (butt - p.Globals()[m.upperArm[kRight]].pos) * 100.0f;
            std::printf("## %-14s %-8s centre %s %5.1f mm on %-16s | butt from shoulder joint %5.1f %5.1f %5.1f cm | touching %2d/15 off %2d | median gap %3.0f worst gap %3.0f in %3.0f mm | eye off sights %.1f cm head tilt %.0f neck %.0f deg\n",
                        Weapons::Id(model), cs.name, sc.centreOn ? "gap" : "OFF", sc.centreGap * 1000.0f, sc.centreBone >= 0 ? p.Rig()[sc.centreBone].name.c_str() : "-", rel.x, rel.y, rel.z,
                        sc.touching, sc.off, sc.medianGap * 1000.0f, sc.worstGap * 1000.0f, sc.worstIn * 1000.0f, p.Metrics().eyeOffSight * 100.0f, p.Metrics().headTilt, p.Metrics().cheekNeckDeg);
            for (int r = 0; r < 5; ++r) {
                std::printf("##      ");
                for (int c = 0; c < 3; ++c) {
                    if (sc.on[r][c]) std::printf(" %5.0f", sc.gap[r][c] * 1000.0f);
                    else std::printf("   off");
                }
                std::printf("\n");
            }
        }
    }
    return 0;
}

// loco_tests probe heft <pistol|rifle>: setting off, stopping and turning with the gun unaimed: how
// far the grip strays from where it is held when settled, tick by tick.
int HeftProbe(Simulation& sim, bool rifle) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.3f, nullptr);
    Character& p    = sim.Player();
    PropDef    def  = rifle ? PropLibrary::Rifle() : PropLibrary::Pistol();
    int        prop = sim.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
    sim.Physics().SetKinematic(sim.Props()[prop].body, true);
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 2.0f, nullptr);
    const auto& m    = p.Rig().Map();
    auto        grip = [&] {
        const Xform w = sim.Physics().GetPose(sim.Props()[prop].body);
        const auto  cr = p.Globals()[m.chest].rot * glm::conjugate(p.Rig()[m.chest].bindGlobal.rot);
        return glm::conjugate(cr) * (p.World().Inverse().Apply(w.pos) - p.Globals()[m.chest].pos);
    };
    const glm::vec3 rest = grip();
    for (int i = 0; i < 150; ++i) {
        PlayerControls k;
        if (i < 60) k = Move(1.0f), k.walk = true;
        sim.Step(k, kDt);
        if (i % 5) continue;
        const glm::vec3 d = (grip() - rest) * 100.0f;
        std::printf("## %3d speed %.2f grip off its hold %5.1f %5.1f %5.1f cm\n", i, glm::length(Flatten(p.Velocity())), d.x, d.y, d.z);
    }
    return 0;
}

// loco_tests probe grip <pistol|rifle>: the right hand around the weapon's grip, in the weapon's
// frame (x right of the gun is -, y up, z ahead; cm): each finger joint and how far it is from the
// nearest part of the gun (mm: + a gap, - inside).
int GripProbe(Simulation& sim, bool rifle) {
    struct Case {
        const char* name;
        bool        aim, crouch, walk;
        float       move;
    };
    const Case cases[] = {{"stand hip", false, false, true, 0.0f}, {"stand aim", true, false, true, 0.0f}, {"walk hip", false, false, true, 1.0f},
                          {"jog hip", false, false, false, 1.0f},  {"crouch hip", false, true, true, 0.0f}};
    std::vector<glm::vec3> wrap;  // the joints that close round the grip, in the weapon's frame
    std::vector<glm::vec3> palm;  // the palm's skin, in the weapon's frame
    float                  offSum = 0.0f, offMost = 0.0f;
    int                    offN = 0;
    for (const Case& cs : cases) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p    = sim.Player();
        PropDef    def  = rifle ? PropLibrary::Rifle() : PropLibrary::Pistol();
        int        prop = sim.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
        sim.Physics().SetKinematic(sim.Props()[prop].body, true);
        PlayerControls c;
        c.interact = true;
        sim.Step(c, kDt);
        Run(sim, 1.5f, nullptr);
        Run(sim, 1.5f, [&](float) {
            PlayerControls k = Move(cs.move);
            k.walk           = cs.walk;
            k.aim            = cs.aim;
            k.crouch         = cs.crouch;
            return k;
        });
        const auto& m    = p.Rig().Map();
        const auto& g    = p.Globals();
        const Xform w    = sim.Physics().GetPose(sim.Props()[prop].body);
        const Xform hand = p.World() * g[m.hand[kRight]];
        const Xform inv  = w.Inverse();
        auto        at   = [&](const glm::vec3& world) { return inv.Apply(world) * 100.0f; };
        std::printf("## %s %s\n", rifle ? "rifle" : "pistol", cs.name);
        const glm::vec3 gripLocal = hand.Inverse().Apply(w.Apply(def.grip)) * 100.0f;
        const glm::vec3 grip      = def.grip * 100.0f;
        std::printf("##   grip point %5.1f %5.1f %5.1f (weapon) = %5.1f %5.1f %5.1f (hand bone) | wrist %5.1f %5.1f %5.1f (weapon)\n", grip.x, grip.y, grip.z, gripLocal.x, gripLocal.y, gripLocal.z,
                    at(hand.pos).x, at(hand.pos).y, at(hand.pos).z);
        {
            float deep = 0.0f, nearest = 1.0f;
            int   n    = 0, close = 0;
            for (const SkinPoint& sp : SkinnedPoints(sim)) {
                // The palm: the hand and its metacarpals, not the phalanges.
                if (!p.Rig().IsDescendant(sp.bone, m.hand[kRight])) continue;
                bool phalanx = false;
                for (int f = 0; f < 5; ++f)
                    for (int k = 0; k < 3; ++k)
                        if (m.finger[kRight][f][k] == sp.bone) phalanx = true;
                if (phalanx) continue;
                if (glm::distance(p.World().Apply(sp.pos), w.Apply(def.grip)) < 0.09f) palm.push_back(inv.Apply(p.World().Apply(sp.pos)));
                const float in = -PartDistance(PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol).front(), inv.Apply(p.World().Apply(sp.pos)));
                if (in > 0.0f) {
                    deep = std::max(deep, in), ++n;
                    if (in > 0.006f && std::getenv("FACES")) {
                        const WeaponPart& gp = PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol).front();
                        const glm::vec3   q  = glm::conjugate(glm::angleAxis(Radians(gp.tiltDeg), glm::vec3(1, 0, 0))) * (inv.Apply(p.World().Apply(sp.pos)) - gp.centre);
                        const glm::vec3   d  = glm::abs(q) - gp.half;
                        const char*       face = d.x >= d.y && d.x >= d.z ? (q.x > 0 ? "left side" : "right side") : d.z >= d.y ? (q.z > 0 ? "front" : "back") : (q.y > 0 ? "top" : "foot");
                        std::printf("##     in %.0f mm through the %s at %.1f %.1f %.1f cm\n", in * 1000.0f, face, q.x * 100, q.y * 100, q.z * 100);
                    }
                }
                nearest = std::min(nearest, -in);
                if (-in < 0.006f) ++close;
            }
            std::printf("##   palm into the grip: %.0f mm deep, %d points; nearest %.0f mm, %d within 6 mm\n", deep * 1000.0f, n, nearest * 1000.0f, close);
        }
        static const char* finger[5] = {"thumb", "index", "middle", "ring", "pinky"};
        for (int f = 0; f < 5; ++f) {
            std::printf("##   %-6s", finger[f]);
            glm::vec3 last(0.0f), before(0.0f);
            for (int k = 0; k < 3; ++k) {
                const int b = m.finger[kRight][f][k];
                if (b < 0) continue;
                const glm::vec3 world = (p.World() * g[b]).pos;
                before                = last;
                last                  = world;
                float       off       = 1.0f;  // the finger's skin (9 mm off its bone) to the gun
                for (const WeaponPart& part : PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol)) off = std::min(off, PartDistance(part, inv.Apply(world)) - 0.009f);
                if (f >= 2 || (rifle && f == 0 && k > 0)) wrap.push_back(inv.Apply(world));
                if (f >= 2) offSum += OffGrip(rifle, inv.Apply(world)), offMost = std::max(offMost, OffGrip(rifle, inv.Apply(world))), ++offN;
                std::printf(" | %5.1f %5.1f %5.1f (%s%2.0f)", at(world).x, at(world).y, at(world).z, off < 0.0f ? "in " : "gap ", std::abs(off) * 1000.0f);
            }
            const glm::vec3 tip = last + (last - before) * 0.8f;
            std::printf(" | tip %5.1f %5.1f %5.1f\n", at(tip).x, at(tip).y, at(tip).z);
        }
    }
    // Every finger joint of both hands against the nearest part of the gun (skin = 9 mm off the
    // bone): + floats, - sunk in. Standing, aiming level, up and down.
    for (int pose = 0; pose < 4; ++pose) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p    = sim.Player();
        PropDef    def  = rifle ? PropLibrary::Rifle() : PropLibrary::Pistol();
        int        prop = sim.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
        sim.Physics().SetKinematic(sim.Props()[prop].body, true);
        PlayerControls c;
        c.interact = true;
        sim.Step(c, kDt);
        Run(sim, 1.5f, nullptr);
        Run(sim, 1.5f, [&](float t) {
            PlayerControls k;
            k.aim       = pose > 0;
            k.lookPitch = pose == 2 && t < 0.5f ? Radians(80.0f) * kDt : pose == 3 && t < 0.5f ? -Radians(80.0f) * kDt : 0.0f;
            return k;
        });
        const auto& m = p.Rig().Map();
        const Xform w = sim.Physics().GetPose(sim.Props()[prop].body);
        static const char* poses[4] = {"hip", "aim", "aim up", "aim down"};
        for (int s = 0; s < 2; ++s) {
            std::printf("## skin %s %-8s %s:", rifle ? "rifle" : "pistol", poses[pose], s == kRight ? "R" : "L");
            for (int f = 0; f < 5; ++f) {
                std::printf("  %c", "timrp"[f]);
                for (int j = 0; j < 3; ++j) {
                    const int b = m.finger[s][f][j];
                    if (b < 0) continue;
                    const glm::vec3 q     = w.Inverse().Apply((p.World() * p.Globals()[b]).pos);
                    float           least = 1.0f;
                    for (const WeaponPart& part : PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol)) least = std::min(least, PartDistance(part, q));
                    std::printf(" %3.0f", (least - 0.009f) * 1000.0f);
                }
            }
            const glm::vec3 hp = w.Inverse().Apply((p.World() * p.Globals()[m.hand[s]]).pos) * 100.0f;
            const glm::vec3 pp = w.Inverse().Apply(p.PalmWorld(static_cast<Side>(s))) * 100.0f;
            std::printf("  | wrist %5.1f %5.1f %5.1f  palm %5.1f %5.1f %5.1f cm  hand err %.1f cm\n", hp.x, hp.y, hp.z, pp.x, pp.y, pp.z, p.Metrics().handError[s] * 100.0f);
        }
    }
    std::printf("## contact: middle, ring and pinky off the grip: mean %.1f mm, worst %.1f mm\n", offSum / static_cast<float>(offN) * 1000.0f, offMost * 1000.0f);
    // The grip box that those joints touch (a finger is ~9 mm thick around its bone): centre,
    // rake (+ = the foot of the grip towards the stock) and how deep it is front to back.
    const float top = rifle ? -0.014f : 0.004f, foot = rifle ? -0.130f : -0.095f;
    float       wide = 0.015f, bw = 0.015f;
    const float cy = (top + foot) * 0.5f, hy = (top - foot) * 0.5f;
    float       best = 1e9f, bz = 0.0f, br = 0.0f, bd = 0.0f, bx = 0.0f;
    const float gripZ = (rifle ? PropLibrary::Rifle() : PropLibrary::Pistol()).grip.z;
    for (float x = -0.004f; x <= 0.0041f; x += 0.001f)
        for (float z = gripZ - 0.03f; z <= gripZ + 0.03f; z += 0.001f)
            for (float rake = -30.0f; rake <= 30.0f; rake += 1.0f)
                for (float deep = 0.017f; deep <= 0.0256f; deep += 0.001f)
                  for (wide = 0.012f; wide <= 0.0171f; wide += 0.001f) {
                    const glm::quat q    = glm::angleAxis(Radians(rake), glm::vec3(1, 0, 0));
                    float           cost = 0.0f;
                    for (const glm::vec3& pt : wrap) {
                        const glm::vec3 local = glm::conjugate(q) * (pt - glm::vec3(x, cy, z));
                        const glm::vec3 d     = glm::abs(local) - glm::vec3(wide, hy, deep);
                        const float     out   = glm::length(glm::max(d, glm::vec3(0.0f)));
                        const float     sd    = out > 0.0f ? out : std::max(d.x, std::max(d.y, d.z));
                        const float     off   = sd - 0.009f;
                        cost += std::min(off * off, 0.0004f) * (off < 0.0f ? 4.0f : 1.0f);
                    }
                    // the palm gives a few millimetres, no more
                    for (const glm::vec3& pt : palm) {
                        const glm::vec3 local = glm::conjugate(q) * (pt - glm::vec3(x, cy, z));
                        const glm::vec3 d     = glm::abs(local) - glm::vec3(wide, hy, deep);
                        const float     sd    = std::max(d.x, std::max(d.y, d.z));
                        if (sd < -0.005f) cost += (sd + 0.005f) * (sd + 0.005f) * 0.5f;
                    }
                    if (cost < best) best = cost, bx = x, bz = z, br = rake, bd = deep, bw = wide;
                }
    std::printf("## fit: centre %.1f %.1f %.1f cm  rake %.0f deg  half %.2f %.2f %.2f cm  rms %.1f mm over %d joints\n", bx * 100, cy * 100, bz * 100, br, bw * 100, hy * 100, bd * 100,
                std::sqrt(best / static_cast<float>(wrap.size())) * 1000.0f, static_cast<int>(wrap.size()));
    return 0;
}

// loco_tests probe armed <pistol|rifle>: holding a weapon standing, walking, crouched: how much
// the shoulders and hands move, what the fingers do, where the stock sits.
int ArmedProbe(Simulation& sim, bool rifle) {
    struct Case {
        const char* name;
        bool        aim, crouch;
        float       move;
    };
    const Case cases[] = {{"stand hip", false, false, 0.0f}, {"walk hip", false, false, 1.0f}, {"jog hip", false, false, 1.0f}, {"sprint hip", false, false, 1.0f}, {"stand aim", true, false, 0.0f},
                          {"walk aim", true, false, 1.0f},   {"crouch hip", false, true, 0.0f}, {"crouch walk hip", false, true, 1.0f},
                          {"crouch aim", true, true, 0.0f},  {"crouch walk aim", true, true, 1.0f}};
    for (const Case& cs : cases) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p    = sim.Player();
        PropDef    def  = rifle ? PropLibrary::Rifle() : PropLibrary::Pistol();
        int        prop = sim.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
        sim.Physics().SetKinematic(sim.Props()[prop].body, true);
        PlayerControls c;
        c.interact = true;
        sim.Step(c, kDt);
        Run(sim, 1.5f, nullptr);
        auto input = [&](float) {
            PlayerControls k = Move(cs.move);
            k.walk           = std::string(cs.name) != "jog hip" && std::string(cs.name) != "sprint hip";
            k.sprint         = std::string(cs.name) == "sprint hip";
            k.aim            = cs.aim;
            k.crouch         = cs.crouch;
            return k;
        };
        Run(sim, 1.5f, input);
        const Skeleton&        sk = p.Rig();
        const auto&            m  = sk.Map();
        std::vector<glm::quat> chest, clav[2];
        Span                   shoulder[2], hand[2], gunAt;
        std::vector<glm::vec3> barrels;
        glm::vec3              stockOff(0.0f), eyeOff(0.0f);
        float                  legs = 10.0f, highest = -90.0f;
        int                    n = 0;
        Run(sim, 2.0f, input, nullptr, [&](float) {
            const auto& g = p.Globals();
            chest.push_back(g[m.chest].rot);
            for (int s = 0; s < 2; ++s) {
                clav[s].push_back(glm::conjugate(g[sk[m.clavicle[s]].parent].rot) * g[m.clavicle[s]].rot);
                shoulder[s].Add(g[m.upperArm[s]].pos - g[m.hips].pos);
                hand[s].Add(g[m.hand[s]].pos - g[m.hips].pos);
            }
            const Prop&     pr    = sim.Props()[prop];
            const Xform     w     = sim.Physics().GetPose(pr.body);
            const Xform     toCh  = p.World().Inverse();
            const glm::vec3 stock = toCh.Apply(w.Apply({0.0f, 0.0f, -pr.def.shape.half.z}));
            gunAt.Add(toCh.Apply(w.pos) - g[m.hips].pos);
            barrels.push_back(toCh.rot * (w.rot * glm::vec3(0, 0, 1)));
            highest = std::max(highest, Degrees(std::asin(std::clamp(barrels.back().y, -1.0f, 1.0f))));
            // The muzzle, the middle and the foot of the gun against its own thighs and shins.
            for (const glm::vec3& at : {pr.def.weapon.muzzle, glm::vec3(0.0f), PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol).front().centre + glm::vec3(0, -0.04f, 0)}) {
                const glm::vec3 q = toCh.Apply(w.Apply(at));
                for (int s = 0; s < 2; ++s)
                    for (const auto& bone : {std::pair<int, int>{m.thigh[s], m.calf[s]}, std::pair<int, int>{m.calf[s], m.foot[s]}}) {
                        const glm::vec3 a = g[bone.first].pos, b = g[bone.second].pos;
                        const float     t = Saturate(glm::dot(q - a, b - a) / std::max(glm::dot(b - a, b - a), 1e-6f));
                        legs = std::min(legs, glm::distance(q, a + (b - a) * t));
                    }
            }
            const glm::quat cr    = g[m.chest].rot * glm::conjugate(sk[m.chest].bindGlobal.rot);
            stockOff += glm::conjugate(cr) * (stock - g[m.upperArm[kRight]].pos);
            const glm::vec3 from = toCh.Apply(w.Apply({0.0f, pr.def.weapon.sight, 0.0f}));
            const glm::vec3 dir  = toCh.rot * (w.rot * glm::vec3(0, 0, 1));
            const glm::quat hr   = g[m.head].rot * glm::conjugate(sk[m.head].bindGlobal.rot);
            const glm::vec3 eye  = g[m.head].pos + hr * glm::vec3(-0.032f, 0.07f, 0.09f);  // the right eye
            const glm::vec3 to   = eye - from;
            const glm::vec3 off  = to - dir * glm::dot(to, dir);
            eyeOff += glm::vec3(glm::length(glm::vec2(off.x, off.z)), off.y, 0.0f);
            ++n;
        });
        auto range = [](const std::vector<glm::quat>& q) {
            float most = 0.0f;
            for (const auto& a : q)
                for (size_t j = 0; j < q.size(); j += 4) most = std::max(most, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(a, q[j]))))));
            return most;
        };
        stockOff /= static_cast<float>(n);
        eyeOff /= static_cast<float>(n);
        auto cm = [](const glm::vec3& v) { return v * 100.0f; };
        std::printf("## %s %s\n", rifle ? "rifle" : "pistol", cs.name);
        std::printf("##   motion: chest %.1f deg  clavicle L %.1f R %.1f deg", range(chest), range(clav[0]), range(clav[1]));
        for (int s = 0; s < 2; ++s) {
            glm::vec3 a = cm(shoulder[s].Size()), b = cm(hand[s].Size());
            std::printf("  %s shoulder %.1f %.1f %.1f hand %.1f %.1f %.1f cm", s == kLeft ? "L" : "R", a.x, a.y, a.z, b.x, b.y, b.z);
        }
        std::printf("\n");
        float swing = 0.0f;
        for (const auto& a : barrels)
            for (const auto& b : barrels) swing = std::max(swing, Degrees(std::acos(std::clamp(glm::dot(a, b), -1.0f, 1.0f))));
        const glm::vec3 travel = cm(gunAt.Size());
        std::printf("##   gun: nearest to the legs' bones %.0f cm, barrel at most %.0f deg up\n", legs * 100.0f, highest);
        std::printf("##   gun: barrel swings %.1f deg, travels %.1f %.1f %.1f cm (side, up, ahead)\n", swing, travel.x, travel.y, travel.z);
        if (rifle)
            std::printf("##   stock from right shoulder joint (chest frame): toward centre %.1f  up %.1f  forward %.1f cm\n", stockOff.x * 100, stockOff.y * 100, stockOff.z * 100);
        std::printf("##   right eye from sight line: side %.1f  up %.1f cm   support hand short by %.1f cm\n", eyeOff.x * 100, eyeOff.y * 100, p.Metrics().handError[kLeft] * 100);
        const char*        slot = cs.aim ? (rifle ? "rifle_aim" : "pistol_aim") : cs.crouch ? (rifle ? "rifle_crouch_idle" : "pistol_crouch_idle") : (rifle ? "rifle_lower" : "pistol_idle");
        Pose               ap;
        std::vector<Xform> ag;
        const Clip*        clip = sim.Anims().Get(slot);
        if (clip) clip->Sample(0.0f, ap, sk), ComputeGlobals(sk, ap, ag);
        for (int s = 0; s < 2; ++s) PrintHand(sk, p.Globals(), clip ? &ag : nullptr, s);
        static const char* finger[5] = {"thumb", "index", "middle", "ring", "pinky"};
        const Xform        w         = sim.Physics().GetPose(sim.Props()[prop].body);
        // The clip as authored against what the game shows: where the chest and the barrel point.
        if (clip && cs.move == 0.0f) {
            const glm::quat gun    = p.World().Inverse().rot * w.rot;
            const glm::quat inHand = glm::conjugate(p.Globals()[m.hand[kRight]].rot) * gun;
            auto            say    = [&](const char* who, const std::vector<Xform>& g) {
                const glm::vec3 c = (g[m.chest].rot * glm::conjugate(sk[m.chest].bindGlobal.rot)) * glm::vec3(0, 0, 1);
                const glm::vec3 h = (g[m.hips].rot * glm::conjugate(sk[m.hips].bindGlobal.rot)) * glm::vec3(0, 0, 1);
                const glm::vec3 b = who[0] == 'g' ? gun * glm::vec3(0, 0, 1) : (g[m.hand[kRight]].rot * inHand) * glm::vec3(0, 0, 1);
                const glm::vec3 r = g[m.hand[kRight]].pos - g[m.hips].pos;
                std::printf("##   %-6s hips yaw %4.0f | chest yaw %4.0f pitch %4.0f | barrel yaw %4.0f pitch %4.0f | right hand from hips %4.0f %4.0f %4.0f cm\n", who, Degrees(std::atan2(h.x, h.z)), Degrees(std::atan2(c.x, c.z)),
                            Degrees(std::asin(std::clamp(c.y, -1.0f, 1.0f))), Degrees(std::atan2(b.x, b.z)), Degrees(std::asin(std::clamp(b.y, -1.0f, 1.0f))), r.x * 100, r.y * 100, r.z * 100);
            };
            say("clip", ag);
            say("game", p.Globals());
        }
        // The weapon offset (in its own frame) that keeps the right fingers out of it and on it.
        if (std::getenv("FIT")) {
            std::vector<glm::vec3> pts;
            for (int f = 0; f < 5; ++f)
                for (int k = 0; k < 3; ++k) pts.push_back(w.Inverse().Apply((p.World() * p.Globals()[m.finger[kRight][f][k]]).pos));
            const glm::vec3 gripC{0.0f, rifle ? -0.052f : -0.03f, rifle ? -0.145f : -0.058f};
            glm::vec3       best(0.0f);
            float           bestCost = 1e9f;
            for (float dx = -0.025f; dx <= 0.0251f; dx += 0.0025f)
                for (float dy = -0.03f; dy <= 0.0301f; dy += 0.0025f)
                    for (float dz = -0.025f; dz <= 0.0251f; dz += 0.0025f) {
                        const glm::vec3 d(dx, dy, dz);
                        float           cost = 0.0f;
                        for (size_t i = 0; i < pts.size(); ++i) {
                            const float in = InWeapon(rifle, pts[i] - d);
                            cost += in * in * 4.0f;
                        }
                        // middle and ring second and third joints wrap the front of the grip
                        for (int i : {7, 8, 10, 11}) {
                            const float gap = std::max(0.0f, glm::length(pts[static_cast<size_t>(i)] - d - gripC) - 0.035f);
                            cost += gap * gap;
                        }
                        cost += glm::dot(d, d) * 0.15f;
                        if (cost < bestCost) bestCost = cost, best = d;
                    }
            std::printf("##   best weapon shift (mm, weapon frame): %.1f %.1f %.1f\n", best.x * 1000, best.y * 1000, best.z * 1000);
        }
        // How deep the weapon is in the body (the hands and forearms hold it, so they are left out).
        {
            float deepest[2] = {0.0f, 0.0f};  // trunk/head/legs, upper arms
            int   count[2]   = {0, 0};
            for (const SkinPoint& sp : SkinnedPoints(sim)) {
                bool skip = false, arm = false;
                for (int s = 0; s < 2; ++s) {
                    if (sk.IsDescendant(sp.bone, m.lowerArm[s])) skip = true;
                    else if (sk.IsDescendant(sp.bone, m.upperArm[s])) arm = true;
                }
                if (skip) continue;
                const float in = InWeapon(rifle, w.Inverse().Apply((p.World() * Xform{sp.pos, kQuatIdentity}).pos)) - 0.009f;
                if (in <= 0.0f) continue;
                deepest[arm ? 1 : 0] = std::max(deepest[arm ? 1 : 0], in);
                ++count[arm ? 1 : 0];
            }
            const glm::quat cr  = p.Globals()[m.chest].rot * glm::conjugate(sk[m.chest].bindGlobal.rot);
            const glm::vec3 gun = glm::conjugate(cr) * (p.World().Inverse().rot * (w.rot * glm::vec3(0, 0, 1)));
            std::printf("##   weapon into the body: trunk %.0f mm (%d points), upper arms %.0f mm (%d) | barrel on the chest: yaw %.0f pitch %.0f deg\n", deepest[0] * 1000.0f, count[0],
                        deepest[1] * 1000.0f, count[1], Degrees(std::atan2(gun.x, gun.z)), Degrees(std::asin(std::clamp(gun.y, -1.0f, 1.0f))));
        }
        std::printf("##   into the weapon (mm, worst joint):");
        for (int s = 0; s < 2; ++s) {
            std::printf("  %s", s == kLeft ? "L" : "R");
            for (int f = 0; f < 5; ++f) {
                float worst = 0.0f;
                for (int k = 0; k < 3; ++k) {
                    const int b = m.finger[s][f][k];
                    if (b < 0) continue;
                    const glm::vec3 at = (p.World() * p.Globals()[b]).pos;
                    worst              = std::max(worst, InWeapon(rifle, w.Inverse().Apply(at)));
                }
                std::printf(" %s %.0f", finger[f], worst * 1000.0f);
            }
        }
        std::printf("\n");
    }
    return 0;
}

}  // namespace

int RunProbe(int argc, char** argv) {
    if (argc < 4) return 1;
    Simulation  sim;
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::printf("## FAIL init: %s\n", err.c_str());
        return 1;
    }
    std::string what = argv[2];
    if (what == "armed") return ArmedProbe(sim, std::string(argv[3]) == "rifle");
    if (what == "sway") return SwayProbe(sim);
    if (what == "grip") return GripProbe(sim, std::string(argv[3]) == "rifle");
    if (what == "heft") return HeftProbe(sim, std::string(argv[3]) == "rifle");
    if (what == "weapon") return WeaponProbe();
    if (what == "stock") return StockProbe(sim, argv[3]);
    if (what == "move") {
        sim.TeleportPlayerTo(argv[3]);
        float seconds = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 4.0f;
        Run(sim, 0.5f, nullptr);
        int i = 0;
        Run(sim, seconds, [](float) { return Move(1.0f); }, nullptr, [&](float t) {
            if (i++ % 10) return;
            const Character& p = sim.Player();
            const auto&      m = p.Metrics();
            std::printf("## t=%5.2f pos=(%6.2f %6.3f %6.2f) v=%5.2f grounded=%d blocked=%.2f state=%s pelvis=%6.3f footErr=(%6.3f %6.3f) stretch=(%.2f %.2f) accel=%7.0f\n", t,
                        p.Position().x, p.Position().y, p.Position().z, glm::length(p.Velocity()), p.Mover().Grounded() ? 1 : 0,
                        p.Mover().BlockedFraction(), ToString(p.State()), m.pelvisOffset, m.footError[0], m.footError[1], m.legStretch[0],
                        m.legStretch[1], m.poseAccel);
        });
        return 0;
    }
    if (what == "posture") {
        // loco_tests probe posture <slot> [slot...]: how the body is held in a clip, in degrees
        // from upright (forward positive): hips to chest, chest to head, and how low the hips are.
        const Skeleton& sk = sim.Player().Skel();
        const auto&     m  = sk.Map();
        for (int a = 3; a < argc; ++a) {
            const Clip* c = sim.Anims().Get(argv[a]);
            if (!c) continue;
            Pose               pose;
            std::vector<Xform> g;
            float              torso = 0.0f, upper = 0.0f, torsoMax = 0.0f, upperMax = 0.0f, hip = 0.0f, hipMin = 9.0f;
            int                n = 0;
            for (int f = 0; f < c->frames; f += 2, ++n) {
                c->Sample(static_cast<float>(f) / c->sampleRate, pose, sk);
                ComputeGlobals(sk, pose, g);
                auto lean = [&](int from, int to) {
                    glm::vec3 d = glm::normalize(g[to].pos - g[from].pos);
                    return Degrees(std::atan2(d.z, d.y));  // forward of upright
                };
                float t1 = lean(m.hips, m.chest), t2 = lean(m.chest, m.head);
                torso += t1, upper += t2;
                torsoMax = std::max(torsoMax, t1), upperMax = std::max(upperMax, t2);
                hip += g[m.hips].pos.y;
                hipMin = std::min(hipMin, g[m.hips].pos.y);
            }
            std::printf("## %-12s %-26s torso %5.1f (max %5.1f)  chest-to-head %5.1f (max %5.1f)  hips %.2f m (min %.2f, standing %.2f)\n", argv[a], c->name.c_str(), torso / n, torsoMax, upper / n,
                        upperMax, hip / n, hipMin, sk.HipHeight());
        }
        return 0;
    }
    if (what == "handtrack") {
        // loco_tests probe handtrack <slot> [step s]: where the left hand is from the right one over a
        // clip (right hand's frame, cm), how fast it goes, and the right hand's own travel: a reload's
        // phases (hand on the magazine, away at the belt, back) read off the closest approaches.
        const Skeleton& sk = sim.Player().Skel();
        const auto&     m  = sk.Map();
        const Clip*     c  = sim.Anims().Get(argv[3]);
        if (!c) {
            std::printf("## no slot %s\n", argv[3]);
            return 1;
        }
        const float        step = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 0.05f;
        Pose               pose;
        std::vector<Xform> g;
        glm::vec3          prevL(0.0f), firstR(0.0f);
        std::printf("## %s (%s) %.2f s, %d frames\n", argv[3], c->name.c_str(), c->duration, c->frames);
        for (float t = 0.0f; t <= c->duration + 1e-4f; t += step) {
            c->Sample(t, pose, sk);
            ComputeGlobals(sk, pose, g);
            const Xform     r     = g[m.hand[kRight]];
            const glm::vec3 l     = g[m.hand[kLeft]].pos;
            const glm::vec3 local = glm::conjugate(r.rot) * (l - r.pos);
            if (t == 0.0f) firstR = r.pos, prevL = l;
            std::printf("## t=%5.2f  L in R (%6.1f %6.1f %6.1f) |%5.1f| cm  L speed %5.2f m/s  L at (%5.2f %5.2f %5.2f)  R moved %5.1f cm\n", t, local.x * 100.0f, local.y * 100.0f,
                        local.z * 100.0f, glm::length(local) * 100.0f, glm::distance(l, prevL) / step, l.x, l.y, l.z, glm::distance(r.pos, firstR) * 100.0f);
            prevL = l;
        }
        return 0;
    }
    if (what == "mine") {
        // loco_tests probe mine <take file> <min speed> <max speed>: steady straight strides in a
        // long motion capture take, best loop candidates first (trimStart / trimEnd for the animset).
        const Skeleton&    sk = sim.Player().Skel();
        ClipImportSettings st;
        st.loop          = false;
        st.autoReference = true;
        st.positionSpace = true;
        ClipImportReport rep;
        auto             clip = ImportClip(argv[3], sk, st, &rep);
        if (!clip) {
            std::printf("## FAIL %s\n", rep.error.c_str());
            return 1;
        }
        const Clip& c  = *clip;
        float       lo = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 3.5f, hi = argc > 5 ? static_cast<float>(std::atof(argv[5])) : 6.0f;
        std::printf("## %s  %.1f s  bones %d  | limb %.1f hand %.1f foot %.1f deg | arms moved %.1f legs %.1f deg | foot height fixed %.1f cm\n", c.name.c_str(), c.duration,
                    rep.matchedBones, rep.limbDirError, rep.handTwistError, rep.footTwistError, rep.armAdjust, rep.legAdjust, rep.footHeightFix * 100.0f);
        std::printf("##   reference pose at %.2f s (score %.1f) | torso %.1f deg | hip height %.1f cm\n", rep.referenceTime, rep.referenceScore, rep.torsoDirError, rep.hipHeightError * 100.0f);
        const int n = c.frames;
        std::vector<float> speed(static_cast<size_t>(n), 0.0f);
        for (int f = 1; f + 1 < n; ++f) speed[static_cast<size_t>(f)] = glm::length(c.motion[static_cast<size_t>(f + 1)].pos - c.motion[static_cast<size_t>(f - 1)].pos) * c.sampleRate * 0.5f;
        std::vector<int> plants;
        for (int f = 1; f < n; ++f) {
            if (c.stance[kLeft][static_cast<size_t>(f)] && !c.stance[kLeft][static_cast<size_t>(f - 1)]) plants.push_back(f);
        }
        struct Cand {
            int   a, b;
            float mean, spread, turn, seam, lean;
        };
        // How far the torso leans from upright over a stride: a burst of acceleration leans three
        // times as much as steady running, and is no use as a loop.
        std::vector<Xform> gl;
        auto leanAt = [&](int f) {
            Pose pose;
            c.Sample(static_cast<float>(f) / c.sampleRate, pose, sk);
            ComputeGlobals(sk, pose, gl);
            glm::vec3 up = glm::normalize(gl[sk.Map().chest].pos - gl[sk.Map().hips].pos);
            return Degrees(std::acos(std::clamp(up.y, -1.0f, 1.0f)));
        };
        std::vector<Cand> cands;
        Pose              pa, pb;
        for (size_t k = 0; k + 1 < plants.size(); ++k) {
            int   a = plants[k], b = plants[k + 1];
            float T = static_cast<float>(b - a) / c.sampleRate;
            if (T < 0.35f || T > 1.6f) continue;
            float mean = 0.0f, mn = 1e9f, mx = 0.0f;
            for (int f = a; f <= b; ++f) {
                mean += speed[static_cast<size_t>(f)];
                mn = std::min(mn, speed[static_cast<size_t>(f)]);
                mx = std::max(mx, speed[static_cast<size_t>(f)]);
            }
            mean /= static_cast<float>(b - a + 1);
            float turn = Degrees(std::abs(c.motion[static_cast<size_t>(b)].yaw - c.motion[static_cast<size_t>(a)].yaw));
            if (mean < lo || mean > hi || turn > 5.0f) continue;
            c.Sample(static_cast<float>(a) / c.sampleRate, pa, sk);
            c.Sample(static_cast<float>(b) / c.sampleRate, pb, sk);
            float lean = 0.0f;
            for (int f = a; f < b; f += 4) lean += leanAt(f);
            lean /= static_cast<float>((b - a + 3) / 4);
            cands.push_back({a, b, mean, mx - mn, turn, Degrees(PoseDistance(sk, pa, pb)), lean});
        }
        std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.seam + x.turn * 2.0f + x.spread * 4.0f + x.lean * 3.0f < y.seam + y.turn * 2.0f + y.spread * 4.0f + y.lean * 3.0f; });
        std::printf("## %zu left-foot plants, %zu steady strides between %.1f and %.1f m/s\n", plants.size(), cands.size(), lo, hi);
        for (size_t k = 0; k < cands.size() && k < 10; ++k) {
            const Cand& x = cands[k];
            std::printf("##  trimStart %.3f trimEnd %.3f  | stride %.2f s  speed %.2f m/s (spread %.2f)  turn %.1f deg  seam %.1f deg  lean %.0f deg\n", static_cast<float>(x.a) / c.sampleRate,
                        c.duration - static_cast<float>(x.b) / c.sampleRate, static_cast<float>(x.b - x.a) / c.sampleRate, x.mean, x.spread, x.turn, x.seam, x.lean);
        }
        return 0;
    }
    if (what == "convert") {
        // loco_tests probe convert: the conversion audit of every clip that came from another rig.
        std::printf("## %-18s %-34s %6s %6s %6s %6s %6s | %6s %6s | %5s %5s\n", "slot", "clip", "limb", "hand", "foot", "handcm", "footcm", "gap", "gaperr", "armadj", "legadj");
        std::printf("##   (columns: degrees limb/hand/foot direction error | cm hand, foot shape | cm hand gap, gap error | degrees arms, legs moved | cm foot height fixed)\n");
        for (const auto& slot : sim.Anims().Slots()) {
            if (!slot.clip) {
                std::printf("## %-18s FAILED %s\n", slot.name.c_str(), slot.error.c_str());
                continue;
            }
            const auto& r = slot.report;
            if (!r.converted) {
                std::printf("## %-18s %-34s same skeleton (bones %d)  speed %.2f hipR %.2f\n", slot.name.c_str(), slot.clip->name.c_str(), r.matchedBones, slot.clip->speed, r.hipHeightRatio);
                continue;
            }
            std::printf("## %-18s %-34s %6.1f %6.1f %6.1f %6.1f %6.1f | %6.1f %6.1f | %5.2f %5.2f\n", slot.name.c_str(), slot.clip->name.c_str(), r.limbDirError, r.handTwistError,
                        r.footTwistError, r.handShapeError * 100.0f, r.footShapeError * 100.0f, r.handGapSource * 100.0f, r.handGapError * 100.0f, r.armAdjust, r.legAdjust);
            std::printf("##     foot height fixed %.1f cm | torso %.1f deg | hip height %.1f cm | reference %.2f s (score %.1f)\n", r.footHeightFix * 100.0f, r.torsoDirError, r.hipHeightError * 100.0f, r.referenceTime, r.referenceScore);
        }
        return 0;
    }
    if (what == "cycle") {
        // loco_tests probe cycle <x> <z>: the blended cycle at one velocity, foot by foot.
        Character&   p = sim.Player();
        BlendSpace2D space = p.StandSpace();
        glm::vec2    q(static_cast<float>(std::atof(argv[3])), static_cast<float>(std::atof(argv[4])));
        glm::vec2    made = space.Evaluate(q);
        float        stride = space.StrideTime();
        std::printf("## produced (%.2f, %.2f) stride %.2f\n", made.x, made.y, stride);
        const int          N = 40;
        Pose               pose;
        std::vector<Xform> g;
        glm::vec3          prev[2];
        for (int i = -1; i < N; ++i) {
            float c[2];
            space.Sample(static_cast<float>((i + N) % N) / N, 0.0f, p.Skel(), pose, c);
            ComputeGlobals(p.Skel(), pose, g);
            glm::vec3 f[2] = {g[p.Skel().Map().foot[0]].pos, g[p.Skel().Map().foot[1]].pos};
            if (i >= 0) {
                float     dtp = stride / N;
                glm::vec3 v0 = (f[0] - prev[0]) / dtp, v1 = (f[1] - prev[1]) / dtp;
                std::printf("## %2d | L c=%.1f pos(%5.2f %5.2f %5.2f) v(%5.1f %5.1f) | R c=%.1f pos(%5.2f %5.2f %5.2f) v(%5.1f %5.1f)\n", i, c[0], f[0].x, f[0].y, f[0].z, v0.x, v0.z, c[1],
                            f[1].x, f[1].y, f[1].z, v1.x, v1.z);
            }
            prev[0] = f[0];
            prev[1] = f[1];
        }
        return 0;
    }
    if (what == "blend") {
        // loco_tests probe blend <stand|crouch> <free|strafe> [speed]: the blend space on its own.
        Character&          p     = sim.Player();
        bool                crouch = argc > 3 && std::string(argv[3]) == "crouch";
        bool                strafe = argc > 4 && std::string(argv[4]) == "strafe";
        float               speed  = argc > 5 ? static_cast<float>(std::atof(argv[5])) : 1.7f;
        const BlendSpace2D& space  = crouch ? p.CrouchSpace() : p.StandSpace();
        for (const auto& smp : space.Samples()) {
            if (smp.clip) std::printf("## sample %-28s at (%5.2f, %5.2f) rate %.2f stride %.2f phase %.2f | marks %d plantL %.2f dutyL %.2f dutyR %.2f plantR %.2f\n", smp.clip->name.c_str(), smp.vel.x,
                                      smp.vel.y, smp.rate, smp.clip->strideTime, smp.clip->phaseOffset, smp.marks ? 1 : 0, smp.leftPlant, smp.duty[0], smp.duty[1], smp.rightPlant);
        }
        if (argc > 6) {
            // Contact flags over one cycle from the clip's phase origin: L then R, 50 columns.
            for (const auto& smp : space.Samples()) {
                const Clip* c = smp.clip;
                if (!c || c->strideTime <= 0.0f) continue;
                int loop = c->frames - 1, n = static_cast<int>(std::lround(c->strideTime * c->sampleRate)), from = static_cast<int>(std::lround(c->phaseOffset * loop));
                for (int side = 0; side < 2; ++side) {
                    char row[51];
                    for (int k = 0; k < 50; ++k) {
                        size_t at = static_cast<size_t>((from + k * n / 50) % loop);
                        row[k]    = c->contact[side][at] ? '#' : c->stance[side][at] ? '+' : '.';  // # ankle still, + rolling on the toes
                    }
                    row[50] = 0;
                    std::printf("## %-28s %c %s  frames %d cycle %d from %d\n", c->name.c_str(), side ? 'R' : 'L', row, c->frames, n, from);
                }
            }
            return 0;
        }
        PrintBlendHeader();
        if (strafe) {
            for (int d = 0; d < 16; ++d) {
                float a = kTwoPi * static_cast<float>(d) / 16.0f;
                PrintBlendRow(AuditBlend(space, p.Skel(), glm::vec2(std::sin(a), std::cos(a)) * speed));
            }
        } else {
            float top = crouch ? 1.4f : 7.2f, step = crouch ? 0.2f : 0.4f;
            for (float v = 0.0f; v <= top + 1e-3f; v += step) PrintBlendRow(AuditBlend(space, p.Skel(), glm::vec2(0.0f, v)));
        }
        return 0;
    }
    if (what == "feet") {
        // loco_tests probe feet <can|nocan> <walk|jog|sprint>: per-tick foot state while moving forward.
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p = sim.Player();
        auto give = [&](const PropDef& def) {
            int idx = sim.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
            sim.Physics().SetKinematic(sim.Props()[idx].body, true);
            PlayerControls c;
            c.interact = true;
            sim.Step(c, kDt);
            Run(sim, 1.5f, nullptr);
        };
        if (std::string(argv[3]) == "can") {
            give(PropLibrary::Can());
            give(PropLibrary::Pistol());
        }
        // loco_tests probe feet aim <x> <y>: aiming with a pistol and moving that way.
        bool      aim = std::string(argv[3]) == "aim";
        glm::vec2 dir(0.0f, 1.0f);
        if (aim) {
            give(PropLibrary::Pistol());
            dir = {static_cast<float>(std::atof(argv[4])), static_cast<float>(std::atof(argv[5]))};
        }
        if (std::string(argv[3]) == "pistol") give(PropLibrary::Pistol());
        // "slides" as the last argument: from standing, only the ticks where a planted foot moves.
        bool fromStart  = std::string(argv[argc - 1]) == "start";
        bool onlySlides = std::string(argv[argc - 1]) == "slides" || fromStart;
        if (onlySlides) Run(sim, 0.9f, [&](float) {
            PlayerControls c;
            c.aim = aim;
            return c;
        });
        std::string gait = argc > 4 ? argv[4] : "jog";
        glm::vec3   prev[2] = {};
        for (int i = 0; i < 150; ++i) {
            PlayerControls c = Move(dir.y, dir.x);
            c.aim            = aim;
            c.walk           = gait == "walk";
            c.sprint         = gait == "sprint";
            sim.Step(c, kDt);
            const auto& db = p.Debug();
            const auto& m  = p.Metrics();
            glm::vec3   foot[2];
            for (int s = 0; s < 2; ++s) foot[s] = p.BoneWorld(p.Skel().Map().foot[s]).pos;
            if (std::string(argv[argc - 1]) == "spikes" ? false : fromStart ? i < 18 : onlySlides ? (m.footSlide[0] > 0.3f || m.footSlide[1] > 0.3f) : i >= 100) {
                std::printf("## %3d v=%.2f phase=%.2f | L c=%.1f lock=%d slide=%.2f spd=%.2f y=%.3f | R c=%.1f lock=%d slide=%.2f spd=%.2f y=%.3f | %s\n", i,
                            glm::length(p.Velocity()), db.phase, db.contact[0], db.locked[0] ? 1 : 0, m.footSlide[0], glm::length(Flatten(foot[0] - prev[0])) / kDt,
                            foot[0].y, db.contact[1], db.locked[1] ? 1 : 0, m.footSlide[1], glm::length(Flatten(foot[1] - prev[1])) / kDt, foot[1].y,
                            db.blend.empty() ? "" : db.blend[0].first.c_str());
            }
            if (fromStart && i < 18) {
                glm::vec3 pos = p.Position();
                std::string mix;
                for (const auto& bl : db.blend) mix += bl.first.substr(0, 9) + " " + std::to_string(bl.second).substr(0, 4) + " ";
                std::printf("##       L target(%.2f %.2f %.2f) lock-body(%.2f %.2f) | R target(%.2f %.2f %.2f) | yaw %.2f | %s\n", db.footTarget[0].x, db.footTarget[0].y, db.footTarget[0].z, db.footLockPos[0].x - pos.x, db.footLockPos[0].z - pos.z, db.footTarget[1].x, db.footTarget[1].y, db.footTarget[1].z, p.Yaw(), mix.c_str());
            }
            if (std::string(argv[argc - 1]) == "spikes" && (m.poseAccel > 2500.0f || m.legStretch[0] > 1.05f || m.legStretch[1] > 1.05f)) {
                std::string mix;
                for (const auto& bl : db.blend) mix += bl.first.substr(0, 12) + " " + std::to_string(bl.second).substr(0, 4) + " ";
                std::printf("## %3d v=%.2f state=%s accel=%.0f speed=%.1f stretch=(%.2f %.2f) switches=%d resteps=%d pelvis=%.3f | %s\n", i, glm::length(p.Velocity()), ToString(p.State()),
                            m.poseAccel, m.poseSpeed, m.legStretch[0], m.legStretch[1], db.switches, db.resteps, m.pelvisOffset, mix.c_str());
                std::printf("##       footTargetY L %.2f R %.2f | footY L %.2f R %.2f | handY L %.2f R %.2f | feetY %.2f hipsY %.2f | contact %.1f %.1f lock %d %d\n", db.footTarget[0].y - p.Position().y, db.footTarget[1].y - p.Position().y, foot[0].y - p.Position().y, foot[1].y - p.Position().y, p.PalmWorld(kLeft).y - p.Position().y, p.PalmWorld(kRight).y - p.Position().y, p.Position().y, p.BoneWorld(p.Skel().Map().hips).pos.y - p.Position().y, db.contact[0], db.contact[1], db.locked[0] ? 1 : 0, db.locked[1] ? 1 : 0);
            }
            prev[0] = foot[0];
            prev[1] = foot[1];
        }
        return 0;
    }
    if (what == "wall") {
        // Rifle against the cover wall at the given distance.
        float d = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 0.4f;
        sim.TeleportPlayerTo("spawn");
        Run(sim, 0.3f, nullptr);
        Character& p   = sim.Player();
        int        idx = sim.AddProp(std::string(argv[3]) == "rifle" ? PropLibrary::Rifle() : PropLibrary::Pistol(), {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
        sim.Physics().SetKinematic(sim.Props()[idx].body, true);
        PlayerControls c;
        c.interact = true;
        sim.Step(c, kDt);
        Run(sim, 1.5f, nullptr);
        sim.TeleportPlayer({4.8f, 0.0f, -9.75f + d}, kPi);
        bool walk = argc > 5;
        for (int i = 0; i < (walk ? 150 : 90); ++i) {
            PlayerControls k;
            k.aim = true;
            if (walk) k.move = {0.0f, 1.0f};
            sim.Step(k, kDt);
            if (i % (walk ? 4 : 6)) continue;
            const auto& db = p.Debug();
            glm::vec3   dir = db.muzzleDirWorld;
            std::printf("## %3d block=%.2f ahead=%.3f ext=%.3f free=%.3f pull=%.3f lift=%.3f inWall=%.3f muzzle=(%.2f %.2f %.2f) dir=(%.2f %.2f %.2f) palmZ=%.2f\n", i,
                        p.Metrics().wallBlock, db.wallAhead, db.wallExt, db.wallFree, db.wallPull, db.wallLift, p.Metrics().muzzleInWall, db.muzzleWorld.x, db.muzzleWorld.y,
                        db.muzzleWorld.z, dir.x, dir.y, dir.z, p.PalmWorld(kRight).z);
        }
        return 0;
    }
    if (what == "edge") {
        // One surveyed edge, as the survey judged it and as play does: probe edge <index>
        const auto& es = sim.ClimbEdges();
        const size_t i = argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 0;
        if (i >= es.size()) return 1;
        const ClimbEdge& e = es[i];
        const LevelBox&  b = sim.GetLevel().boxes[static_cast<size_t>(e.box)];
        std::printf("## edge %zu %s h=%.2f a=(%.2f %.2f %.2f) b=(%.2f %.2f %.2f) n=(%.2f %.2f) stand=(%.2f %.2f %.2f) box c=(%.2f %.2f %.2f) half=(%.2f %.2f %.2f)\n", i,
                    ClimbKindName(e.kind), e.height, e.a.x, e.a.y, e.a.z, e.b.x, e.b.y, e.b.z, e.normal.x, e.normal.z, e.stand.x, e.stand.y, e.stand.z, b.center.x, b.center.y,
                    b.center.z, b.half.x, b.half.y, b.half.z);
        auto judge = [&](const char* label, const glm::vec3& feet) {
            {  // the standing-room sweep on top, as ProbeAt makes it, alone
                RayHit          hit;
                const glm::vec3 spot = feet - e.normal * (glm::dot(feet - e.a, e.normal) + 0.55f) + kUp * e.height;
                const bool      room = sim.Physics().SweepSphere(spot + kUp * 0.35f, spot + kUp * 1.6f, 0.27f, hit, Layer::Static | Layer::Vehicle, -1);
                std::printf("## %-10s room sweep at (%.3f %.3f %.3f): %s frac=%.3f point=(%.3f %.3f %.3f)\n", label, spot.x, spot.y, spot.z, room ? "HIT" : "clear", hit.fraction,
                            hit.point.x, hit.point.y, hit.point.z);
            }
            float       h = 0.0f;
            glm::vec3   face{0.0f};
            std::string why;
            const int   k = Character::ProbeEdge(sim.Physics(), feet, -e.normal, &h, &face, &why);
            std::printf("## %-10s feet=(%.3f %.3f %.3f) -> %s h=%.2f face=(%.2f %.2f %.2f) %s\n", label, feet.x, feet.y, feet.z, ClimbKindName(k), h, face.x, face.y, face.z, why.c_str());
        };
        judge("stand", e.stand);
        const glm::vec3 m     = 0.5f * (e.a + e.b);
        const glm::vec3 along = SafeNormalize(e.b - e.a, glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 feet  = e.stand + along * glm::dot(m - e.stand, along);
        judge("middle", feet);
        sim.Reset();
        judge("reset", feet);
        Run(sim, 0.6f, nullptr);
        judge("run", feet);
        sim.TeleportPlayer(feet, YawOf(-e.normal));
        Run(sim, 0.6f, nullptr);
        std::printf("## settled pos=(%.3f %.3f %.3f) yaw=%.3f want %.3f\n", sim.Player().Position().x, sim.Player().Position().y, sim.Player().Position().z, sim.Player().Yaw(),
                    YawOf(-e.normal));
        for (int f = 0; f < 6; ++f) {
            PlayerControls in;
            in.jump = f == 0;
            sim.Step(in, kDt);
            std::printf("## play %d active=%d why=%s\n", f, sim.Player().Traversal().active ? 1 : 0, sim.Player().Traversal().why.c_str());
        }
        return 0;
    }
    if (what == "idle") {
        // Teleport to a marker and stand still: probe idle <marker>
        if (argc < 4 || !sim.TeleportPlayerTo(argv[3])) return 1;
        Character& p = sim.Player();
        for (int i = 0; i <= 240; ++i) {
            if (i % 30 == 0)
                std::printf("## t=%.1f pos=(%.2f %.2f %.2f) yaw=%.2f state=%s v=%.2f\n", static_cast<float>(i) * kDt, p.Position().x, p.Position().y, p.Position().z, p.Yaw(),
                            ToString(p.State()), glm::length(p.Velocity()));
            sim.Step(PlayerControls{}, kDt);
        }
        return 0;
    }
    if (what == "cover") {
        // Aiming over a wall of the cover station: probe cover <pistol|rifle> <cover0_5..cover2_2> [crouch]
        const bool  rifle = argc > 3 && std::string(argv[3]) == "rifle";
        const char* wall  = argc > 4 ? argv[4] : "cover1_4";
        const bool  crouch = argc > 5;
        sim.Reset();
        if (!sim.TeleportPlayerTo(wall)) return 1;
        Run(sim, 0.3f, nullptr);
        Character& p = sim.Player();
        {  // as the weapon_over_cover test gives it: picked up from in front, at the wall
            const int idx = sim.AddProp(rifle ? PropLibrary::Rifle() : PropLibrary::Pistol(), {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
            sim.Physics().SetKinematic(sim.Props()[idx].body, true);
            PlayerControls c;
            c.interact = true;
            sim.Step(c, kDt);
            Run(sim, 1.5f, nullptr);
        }
        Run(sim, 0.4f, nullptr);
        const glm::vec3 board = {sim.GetLevel().FindMarker(wall)->pos.x, 1.3f, -36.0f};
        auto            ctl   = [&](bool aim, bool fire) {
            const glm::vec3 d = board - sim.Camera().Position();
            sim.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
            PlayerControls c;
            c.crouch = crouch;
            c.aim    = aim;
            c.fire   = fire;
            return c;
        };
        Run(sim, 0.8f, [&](float) { return ctl(false, false); });
        for (int i = 0; i < 144; ++i) {
            const float t = static_cast<float>(i) * kDt;
            sim.Step(ctl(true, t > 1.0f && std::fmod(t, 0.35f) < 0.1f), kDt);
            if (i % 5 && i > 20 && p.Metrics().muzzleInWall <= 0.0f && p.Metrics().poseAccel < 2500.0f) continue;
            const auto& db = p.Debug();
            const auto& m  = p.Metrics();
            const glm::vec3 to  = SafeNormalize(SafeNormalize(board - db.muzzleWorld, kFwd) + kUp * std::tan(std::min(m.recoil, 0.5f)), kFwd);
            const float     off = Degrees(std::acos(std::clamp(glm::dot(db.muzzleDirWorld, to), -1.0f, 1.0f)));
            std::printf("## %3d crouch=%d eye=%.2f need=%+.3f eyeOver=%+.3f dist=%.2f | low need=%+.3f over=%+.3f dist=%.2f | top=%.2f lift=%.3f rise=%d block=%.2f wallLift=%.2f pull=%.2f inWall=%.3f muzzle=(%.2f %.2f) up=%.2f aimErr=%.1f off=%.1f recoil=%.3f face=%.2f deficit=%.3f now=%+.3f lowest=%.2f palmY=%.2f tipY=%.2f aimA=%.2f low=%.2f careful=%d under=%d@%.2f accel=%.0f(%s)\n", i,
                        p.Crouched() ? 1 : 0, db.coverEye, db.coverNeed, db.coverEyeOver, db.coverDist, db.coverLowNeed, db.coverLowEyeOver, db.coverLowDist, m.coverTop, m.coverLift,
                        m.coverRise ? 1 : 0, m.wallBlock, db.wallLift, db.wallPull, m.muzzleInWall, db.muzzleWorld.y, db.muzzleWorld.z, db.muzzleDirWorld.y, m.aimErrorDeg, off, m.recoil, db.coverFaceTop, db.coverDeficit, db.coverNow, db.coverLowest, db.coverPalmY, db.coverTipY, db.aimAlpha, db.carriedLow, db.careful ? 1 : 0, db.coverUnder, db.coverUnderY, m.poseAccel, db.accelBone >= 0 ? p.Skel()[db.accelBone].name.c_str() : "-");
        }
        return 0;
    }
    if (what == "sweep") {
        // Where a clip points the right arm along its length: the forearm's direction (pitch up from
        // level, yaw left of straight ahead, degrees) and the right hand against the chest, m; and the
        // left hand's height. For an aim sweep, which frame is which aim. `probe sweep <slot>`.
        const Skeleton& sk = sim.Skel();
        const auto&     m  = sk.Map();
        const Clip*     c  = sim.Anims().Get(argv[3]);
        if (!c) {
            std::printf("## no such slot\n");
            return 1;
        }
        std::printf("## %s dur=%.2f frames=%d loop=%d\n", argv[3], c->duration, c->frames, c->loop ? 1 : 0);
        Pose               pose;
        std::vector<Xform> g;
        for (int i = 0; i <= 20; ++i) {
            const float t = c->duration * static_cast<float>(i) / 20.0f;
            c->Sample(t, pose, sk);
            ComputeGlobals(sk, pose, g);
            const glm::vec3 el = g[static_cast<size_t>(m.lowerArm[kRight])].pos, ha = g[static_cast<size_t>(m.hand[kRight])].pos, ch = g[static_cast<size_t>(m.chest)].pos;
            const glm::vec3 f  = SafeNormalize(ha - el, kFwd);
            std::printf("## t %.2f  forearm pitch %6.1f yaw %6.1f | right hand from chest (%5.2f %5.2f %5.2f) | left hand y %.2f\n", t, Degrees(std::asin(std::clamp(f.y, -1.0f, 1.0f))),
                        Degrees(std::atan2(f.x, f.z)), ha.x - ch.x, ha.y - ch.y, ha.z - ch.z, g[static_cast<size_t>(m.hand[kLeft])].pos.y);
        }
        return 0;
    }
    if (what == "twist") {
        // How far recorded people turn the right upper arm and forearm about their own length and bend
        // the wrist, measured as weapon_draw_holster measures the character (off the bind pose, in the
        // parent's frame): a person's range to judge the IK by. `probe twist all` or a slot filter.
        const Skeleton& sk = sim.Skel();
        const auto&     m  = sk.Map();
        auto twistSwing = [&](const std::vector<Xform>& g, int joint, const glm::vec3& along, float& tw, float& sw) { ArmTwistSwing(sk, g, joint, along, tw, sw); };
        const glm::vec3 fore = sk[m.hand[kRight]].bindGlobal.pos - sk[m.lowerArm[kRight]].bindGlobal.pos;
        const glm::vec3 up   = sk[m.lowerArm[kRight]].bindGlobal.pos - sk[m.upperArm[kRight]].bindGlobal.pos;
        struct Row { std::string slot; float upper, upperAt, raise, fore, wrist, upperRate, foreRate; };
        std::vector<Row> rows;
        Pose               pose;
        std::vector<Xform> g;
        for (const auto& slot : sim.Anims().Slots()) {
            if (!slot.clip || (std::string(argv[3]) != "all" && slot.name.find(argv[3]) == std::string::npos)) continue;
            Row r{slot.name, 0, 0, 0, 0, 0, 0, 0};
            // The turn about itself per sixtieth of a second, as a tick sees it.
            const glm::vec3 upLocal   = glm::conjugate(sk[m.upperArm[kRight]].bindGlobal.rot) * up;
            const glm::vec3 foreLocal = glm::conjugate(sk[m.lowerArm[kRight]].bindGlobal.rot) * fore;
            glm::quat       upPrev, forePrev;
            for (int i = 0; i * kDt <= slot.clip->duration; ++i) {
                slot.clip->Sample(static_cast<float>(i) * kDt, pose, sk);
                ComputeGlobals(sk, pose, g);
                const glm::quat upRel   = glm::conjugate(g[static_cast<size_t>(sk[m.upperArm[kRight]].parent)].rot) * g[static_cast<size_t>(m.upperArm[kRight])].rot;
                const glm::quat foreRel = glm::conjugate(g[static_cast<size_t>(sk[m.lowerArm[kRight]].parent)].rot) * g[static_cast<size_t>(m.lowerArm[kRight])].rot;
                if (i > 0) {
                    r.upperRate = std::max(r.upperRate, TwistStep(upPrev, upRel, upLocal));
                    r.foreRate  = std::max(r.foreRate, TwistStep(forePrev, foreRel, foreLocal));
                }
                upPrev = upRel, forePrev = foreRel;
                if (i % 4) continue;
                const float t = static_cast<float>(i) * kDt;
                float tw, sw;
                twistSwing(g, m.upperArm[kRight], up, tw, sw);
                if (tw > r.upper) {
                    r.upper = tw, r.upperAt = t;
                    // How high the elbow is then: degrees of the upper arm above hanging straight down.
                    const glm::vec3 u = SafeNormalize(g[static_cast<size_t>(m.lowerArm[kRight])].pos - g[static_cast<size_t>(m.upperArm[kRight])].pos, -kUp);
                    r.raise           = Degrees(std::acos(std::clamp(glm::dot(u, -kUp), -1.0f, 1.0f)));
                }
                twistSwing(g, m.lowerArm[kRight], fore, tw, sw);
                r.fore = std::max(r.fore, tw);
                twistSwing(g, m.hand[kRight], glm::conjugate(sk[m.hand[kRight]].bindGlobal.rot) * fore, tw, sw);
                r.wrist = std::max(r.wrist, sw);
            }
            rows.push_back(r);
        }
        // Fastest turns about itself first (`probe twist all rate`), else the furthest.
        const bool byRate = argc > 4 && std::string(argv[4]) == "rate";
        std::sort(rows.begin(), rows.end(), [&](const Row& a, const Row& b) { return byRate ? a.upperRate > b.upperRate : a.upper > b.upper; });
        for (size_t i = 0; i < rows.size() && i < 25; ++i)
            std::printf("## %-26s upper arm wrung %5.1f (t %.2f, elbow raised %3.0f) | forearm wrung %5.1f | wrist bent %5.1f | per tick: upper arm %4.1f forearm %4.1f\n",
                        rows[i].slot.c_str(), rows[i].upper, rows[i].upperAt, rows[i].raise, rows[i].fore, rows[i].wrist, rows[i].upperRate, rows[i].foreRate);
        float fm = 0.0f, wm = 0.0f, ur = 0.0f, fr = 0.0f;
        for (const Row& r : rows) fm = std::max(fm, r.fore), wm = std::max(wm, r.wrist), ur = std::max(ur, r.upperRate), fr = std::max(fr, r.foreRate);
        std::printf("## per tick, the most: upper arm %.1f, forearm %.1f deg\n", ur, fr);
        std::printf("## %zu clips | most: upper arm %.1f, forearm %.1f, wrist %.1f\n", rows.size(), rows.empty() ? 0.0f : rows[0].upper, fm, wm);
        return 0;
    }
    if (what == "draw") {
        // Per-tick trace of a pistol holster + draw.
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p   = sim.Player();
        int        idx = sim.AddProp(std::string(argv[3]) == "rifle" ? PropLibrary::Rifle() : PropLibrary::Pistol(), {p.Position() + p.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
        sim.Physics().SetKinematic(sim.Props()[idx].body, true);
        PlayerControls c;
        c.interact = true;
        sim.Step(c, kDt);
        Run(sim, 1.5f, nullptr);
        glm::vec3 prevW = sim.Physics().GetPose(sim.Props()[idx].body).pos, prevP = p.PalmWorld(kRight);
        glm::quat upWas, foreWas, upWasL, foreWasL;
        // `jogturn`: jogging with the camera swung 5 rad/s one way and back every 0.8 s, as
        // weapon_draw_holster's turning mode (put away at tick 0, drawn at 72).
        // `stand`: standing, with weapon_draw_holster's timing. `crouch`: the same, crouched.
        const bool jogTurn = argc > 4 && std::string(argv[4]) == "jogturn";
        const bool crouch  = argc > 4 && std::string(argv[4]) == "crouch";
        const bool stand   = crouch || (argc > 4 && std::string(argv[4]) == "stand");
        const bool sprint  = argc > 4 && std::string(argv[4]) == "sprint";
        const bool jog     = sprint || (argc > 4 && std::string(argv[4]) == "jog");  // jogging (or sprinting), no turn
        const int  drawAt  = jogTurn || stand || jog ? 72 : 45;
        for (int i = 0; i < (jogTurn || stand || jog ? 150 : 110); ++i) {
            PlayerControls k;
            k.crouch = crouch;
            if (jogTurn || jog) {
                const float t = static_cast<float>(i < drawAt ? i : i - drawAt) * kDt;
                k             = Move(1.0f);
                k.sprint      = sprint;
                k.lookYaw     = jogTurn ? (std::fmod(t, 0.8f) < 0.4f ? 1.0f : -1.0f) * 5.0f * kDt : 0.0f;
            }
            if (i == 0) k.equip = 0;
            if (i == drawAt) k.equip = std::string(argv[3]) == "rifle" ? 2 : 1;
            sim.Step(k, kDt);
            glm::vec3 w = sim.Physics().GetPose(sim.Props()[idx].body).pos, palm = p.PalmWorld(kRight);
            // The arm as weapon_draw_holster judges it: upper arm and forearm wrung, wrist bent; and
            // which way the upper arm and the forearm point, in the chest's frame (x out to the right, y up, z forward).
            const Skeleton& sk = p.Skel();
            const auto&     hm = sk.Map();
            const auto&     g  = p.Globals();
            const glm::vec3 fore = sk[hm.hand[kRight]].bindGlobal.pos - sk[hm.lowerArm[kRight]].bindGlobal.pos;
            const glm::vec3 up   = sk[hm.lowerArm[kRight]].bindGlobal.pos - sk[hm.upperArm[kRight]].bindGlobal.pos;
            float uTw, uSw, fTw, fSw, hTw, hSw;
            ArmTwistSwing(sk, g, hm.upperArm[kRight], up, uTw, uSw);
            ArmTwistSwing(sk, g, hm.lowerArm[kRight], fore, fTw, fSw);
            ArmTwistSwing(sk, g, hm.hand[kRight], glm::conjugate(sk[hm.hand[kRight]].bindGlobal.rot) * fore, hTw, hSw);
            const glm::quat chest = g[static_cast<size_t>(hm.chest)].rot * glm::conjugate(sk[hm.chest].bindGlobal.rot);
            const glm::vec3 el    = glm::conjugate(chest) * SafeNormalize(g[static_cast<size_t>(hm.lowerArm[kRight])].pos - g[static_cast<size_t>(hm.upperArm[kRight])].pos, -kUp);
            const glm::vec3 fa    = glm::conjugate(chest) * SafeNormalize(g[static_cast<size_t>(hm.hand[kRight])].pos - g[static_cast<size_t>(hm.lowerArm[kRight])].pos, -kUp);
            auto rel = [&](int j) { return glm::conjugate(g[static_cast<size_t>(sk[j].parent)].rot) * g[static_cast<size_t>(j)].rot; };
            const glm::quat upNow = rel(hm.upperArm[kRight]), foreNow = rel(hm.lowerArm[kRight]);
            const float     upSpin   = i ? TwistStep(upWas, upNow, glm::conjugate(sk[hm.upperArm[kRight]].bindGlobal.rot) * up) : 0.0f;
            const float     foreSpin = i ? TwistStep(foreWas, foreNow, glm::conjugate(sk[hm.lowerArm[kRight]].bindGlobal.rot) * fore) : 0.0f;
            upWas = upNow, foreWas = foreNow;
            if (argc > 5 && std::string(argv[5]) == "reach") {
                // Can the hand get to the weapon where it hangs? The shoulder to its grip, the palm to
                // it, the arm's length; the palm and the grip from the shoulder in the chest's frame.
                const glm::vec3 sh   = p.BoneWorld(hm.upperArm[kRight]).pos;
                const glm::vec3 grip = p.HolsterPlace(std::string(argv[3]) == "rifle").Apply(sim.Props()[idx].def.grip);
                const float     arm  = glm::length(up) + glm::length(fore) + 0.08f;
                const glm::vec3 pc = glm::conjugate(chest) * (palm - sh), gc = glm::conjugate(chest) * (grip - sh);
                (void)arm, (void)gc;
                // The upper arm behind the trunk and the elbow's fold, as weapon_draw_holster judges them.
                const float behind = Degrees(std::asin(std::clamp(-el.z, -1.0f, 1.0f))), elbow = Degrees(std::acos(std::clamp(glm::dot(-el, fa), -1.0f, 1.0f)));
                float       head   = 9.0f;  // the weapon off the head, as weapon_draw_holster measures it
                {
                    const Xform      pose = sim.Physics().GetPose(sim.Props()[idx].body);
                    const WeaponDef& wd   = sim.Props()[idx].def.weapon;
                    const glm::vec3  hd   = p.BoneWorld(hm.head).pos;
                    const glm::vec3  top  = hd + (p.BoneWorld(hm.head).rot * glm::conjugate(sk[hm.head].bindGlobal.rot)) * glm::vec3(0.0f, 0.09f, 0.02f);
                    for (int n = 0; n <= 32; ++n) {
                        const glm::vec3 x  = glm::mix(pose.Apply(wd.butt), pose.Apply(wd.muzzle), static_cast<float>(n) / 32.0f);
                        const glm::vec3 hh = top - hd;
                        head = std::min(head, glm::distance(x, hd + hh * std::clamp(glm::dot(x - hd, hh) / std::max(glm::dot(hh, hh), 1e-6f), 0.0f, 1.0f)));
                    }
                }
                // The elbow and the wrist from the shoulder, and the way the elbow was sent (chest frame).
                const glm::vec3 ec = glm::conjugate(chest) * (p.BoneWorld(hm.lowerArm[kRight]).pos - sh), wc = glm::conjugate(chest) * (p.BoneWorld(hm.hand[kRight]).pos - sh);
                const glm::vec3 pl = p.Debug().drawPole;
                const int ab = p.Debug().accelBone;
                std::printf("## %3d elb (%5.2f %5.2f %5.2f) wri (%5.2f %5.2f %5.2f) pole (%5.2f %5.2f %5.2f) accel %5.0f %s\n", i, ec.x, ec.y, ec.z, wc.x, wc.y, wc.z, pl.x, pl.y, pl.z,
                            p.Metrics().poseAccel, ab >= 0 ? sk[ab].name.c_str() : "-");
                // The support arm: its weight on the weapon, its elbow and wrist from its shoulder (chest
                // frame), how far it span about itself.
                {
                    const glm::vec3 upL   = sk[hm.lowerArm[kLeft]].bindGlobal.pos - sk[hm.upperArm[kLeft]].bindGlobal.pos;
                    const glm::vec3 foreL = sk[hm.hand[kLeft]].bindGlobal.pos - sk[hm.lowerArm[kLeft]].bindGlobal.pos;
                    const glm::quat uN = rel(hm.upperArm[kLeft]), fN = rel(hm.lowerArm[kLeft]);
                    const float     uS = i ? TwistStep(upWasL, uN, glm::conjugate(sk[hm.upperArm[kLeft]].bindGlobal.rot) * upL) : 0.0f;
                    const float     fS = i ? TwistStep(foreWasL, fN, glm::conjugate(sk[hm.lowerArm[kLeft]].bindGlobal.rot) * foreL) : 0.0f;
                    upWasL = uN, foreWasL = fN;
                    const glm::vec3 shL = p.BoneWorld(hm.upperArm[kLeft]).pos;
                    const glm::vec3 eL = glm::conjugate(chest) * (p.BoneWorld(hm.lowerArm[kLeft]).pos - shL), hL = glm::conjugate(chest) * (p.BoneWorld(hm.hand[kLeft]).pos - shL);
                    std::printf("## %3d left w %.2f gap %.3f elb (%5.2f %5.2f %5.2f) wri (%5.2f %5.2f %5.2f) spin %4.1f %4.1f\n", i, p.Debug().supportW, p.Debug().supportGap, eL.x, eL.y, eL.z, hL.x, hL.y,
                                hL.z, uS, fS);
                }
                std::printf("## %3d eq=%d take %.2f arm %.2f | palm (%5.2f %5.2f %5.2f) to grip %.3f at (%5.2f %5.2f %5.2f) | step palm %.3f gun %.3f | behind %4.0f elbow %4.0f spin %3.0f %3.0f wrist %4.0f %3.0f | attach %.2f push %.3f over %.2f head %.3f\n", i,
                            static_cast<int>(p.Equipped()), p.Debug().drawTake, p.Debug().drawArm, pc.x, pc.y, pc.z, glm::distance(palm, grip), p.Debug().drawAt.x, p.Debug().drawAt.y,
                            p.Debug().drawAt.z, glm::length(palm - prevP), glm::length(w - prevW), behind, elbow, upSpin, foreSpin, hTw, hSw, sim.Props()[idx].attachT, p.Debug().headPush,
                            p.Debug().overShoulder, head);
                prevW = w, prevP = palm;
                continue;
            }
            {
                // The rifle off the head, as weapon_draw_holster measures it, and as the hand's push saw it.
                const Xform      pose = sim.Physics().GetPose(sim.Props()[idx].body);
                const WeaponDef& wd   = sim.Props()[idx].def.weapon;
                const glm::vec3  hd   = p.BoneWorld(hm.head).pos;
                const glm::vec3  top  = hd + (p.BoneWorld(hm.head).rot * glm::conjugate(sk[hm.head].bindGlobal.rot)) * glm::vec3(0.0f, 0.09f, 0.02f);
                float            gap  = 9.0f;
                for (int n = 0; n <= 32; ++n) {
                    const glm::vec3 x  = glm::mix(pose.Apply(wd.butt), pose.Apply(wd.muzzle), static_cast<float>(n) / 32.0f);
                    const glm::vec3 hh = top - hd;
                    gap = std::min(gap, glm::distance(x, hd + hh * std::clamp(glm::dot(x - hd, hh) / std::max(glm::dot(hh, hh), 1e-6f), 0.0f, 1.0f)));
                }
                std::printf("## %3d head gap %.3f (hand saw %.3f) over shoulder %.2f push %.3f of %.3f yaw %6.1f | ", i, gap, p.Debug().headGap, p.Debug().overShoulder, p.Debug().headPush, p.Debug().headWant, Degrees(p.Yaw()));
            }
            std::printf("## %3d spin up %4.1f fore %4.1f | take %.3f leave %.3f share %6.2f | ", i, upSpin, foreSpin, p.Debug().drawTake, p.Debug().drawLeave, p.Debug().foreShare);
            std::printf("## %3d eq=%d drawing=%d attachT=%.3f weaponStep=%.3f palmStep=%.3f | upper wrung %5.1f swung %5.1f | fore wrung %5.1f | wrist bent %5.1f | upper (%5.2f %5.2f %5.2f) fore (%5.2f %5.2f %5.2f)\n",
                        i, static_cast<int>(p.Equipped()), p.Drawing() ? 1 : 0, sim.Props()[idx].attachT, glm::length(w - prevW), glm::length(palm - prevP), uTw, uSw, fTw, hSw,
                        el.x, el.y, el.z, fa.x, fa.y, fa.z);
            prevW = w;
            prevP = palm;
        }
        return 0;
    }
    if (what == "clip") {
        const Clip* c = sim.Anims().Get(argv[3]);
        if (!c) {
            std::printf("## no such slot\n");
            return 1;
        }
        std::printf("## %s dur=%.2f frames=%d speed=%.2f inPlace=%d stride=%.2f phase=%.2f\n", c->name.c_str(), c->duration, c->frames, c->speed,
                    c->inPlace ? 1 : 0, c->strideTime, c->phaseOffset);
        for (int f = 0; f < c->frames; f += std::max(1, c->frames / 40)) {
            std::printf("##  f=%3d  hL=%6.3f cL=%d   hR=%6.3f cR=%d   root=(%.2f %.2f)\n", f, c->footHeight[kLeft][f], c->contact[kLeft][f],
                        c->footHeight[kRight][f], c->contact[kRight][f], c->motion[f].pos.x, c->motion[f].pos.z);
        }
        return 0;
    }
    return 1;
}

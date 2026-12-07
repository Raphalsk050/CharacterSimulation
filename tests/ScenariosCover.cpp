// Cover (character/CharacterCover.cpp): the cover key at a wall or a low obstacle.
//   e2e   cover_take        at high and low walls of the cover row, empty-handed, pistol, rifle:
//                           in, turned round, back to the face, crouched behind the low ones; the
//                           body out of the wall, the pose steady
//         cover_slide       along a long wall, high and low: at the cover's pace, the feet in step,
//                           stopped short of the end on the corner idle, back the other way
//         cover_peek        aimed from low cover (up over it), blind (the weapon alone), from the
//                           end of a high one (out round it), and back after
//         cover_leave       the key again, the stick held away, a jump over low cover
//         cover_refused     nothing in reach, a wall too short, a post too narrow, cover off
//         cover_lost        the wall taken away while it slides along it
//         cover_hurt        shot in cover (a few rounds, then one that knocks it down), killed there
//         cover_switch      the weapon changed in cover: none, pistol, rifle
//         cover_shoulder    aimed from either end of high cover: the camera over the shoulder on the
//                           open side; the stick toward the closed side; along the wall; back after
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

PlayerControls Press() {
    PlayerControls c;
    c.cover = true;
    return c;
}

// A wall standing across `along`, its face `ahead` m in front of `from`, facing back at it.
int AddWall(Simulation& sim, const glm::vec3& from, const glm::vec3& along, float ahead, float width, float height, float thick = 0.25f) {
    ShapeDesc box;
    box.type = ShapeDesc::Box;
    box.half = {0.5f * width, 0.5f * height, 0.5f * thick};
    return sim.Physics().AddBody(box, {from + along * (ahead + 0.5f * thick) + kUp * (0.5f * height), FromTo(kFwd, along)}, 0.0f, Layer::Static, Layer::All,
                                 {BodyKind::World, -1, -1, false}, 0.9f, 0.05f);
}

// The cover row's wall in front of a mark (level section 14).
int RowWall(Simulation& sim, const Level::Marker& mk) {
    for (const LevelBox& b : sim.GetLevel().boxes) {
        if (std::abs(b.center.x - mk.pos.x) < 0.05f && std::abs(b.center.z - (mk.pos.z - 0.675f)) < 0.05f) return b.body;
    }
    return -1;
}

// How far the body goes into a wall: trunk, head and legs, and the arms.
struct Into {
    float       body = 0.0f, arms = 0.0f;
    std::string where;  // the part furthest in, and on what clip
    void        Add(Simulation& sim, const Character& p, int wall) {
        const Ragdoll& rd = p.GetRagdoll();
        for (int k = 0; k < Ragdoll::PartCount && k < static_cast<int>(rd.Parts().size()); ++k) {
            const float in   = sim.Physics().Overlap(rd.Parts()[static_cast<size_t>(k)].body, wall, 0.0f);
            float&      most = Ragdoll::IsArm(k) ? arms : body;
            if (in > most && in > std::max(body, arms)) {
                char buf[48];
                std::snprintf(buf, sizeof buf, " (%s, %.2f s on it)", ToString(p.Cover().phase), p.Cover().clipFor);
                where = std::string(RagdollPartName(k)) + " on " + p.Debug().clipName + buf;
            }
            most = std::max(most, in);
        }
    }
};

bool Starts(const std::string& s, const char* with) { return s.rfind(with, 0) == 0; }

void Take(Simulation& sim, Report& r) {
    struct Case {
        const char* marker;
        WeaponModel weapon;
        bool        low;
        const char* slot;  // the clips it should play, still
    };
    const Case cases[] = {
        {"cover2_2", WeaponModel::None, false, "cover_u_high_"},  {"cover2_2", WeaponModel::Pistol, false, "cover_u_high_"},
        {"cover2_2", WeaponModel::Rifle, false, "cover_2h_high_"}, {"cover1_6", WeaponModel::Rifle, false, "cover_2h_high_"},
        {"cover1_4", WeaponModel::Rifle, true, "cover_2h_low_"},  {"cover1_2", WeaponModel::None, true, "cover_u_low_"},
        {"cover1_2", WeaponModel::Pistol, true, "cover_u_low_"},   {"cover1", WeaponModel::Rifle, true, "cover_2h_low_"},
    };
    for (const Case& k : cases) {
        sim.Reset();
        sim.TeleportPlayerTo(k.marker);
        const Level::Marker* mk   = sim.GetLevel().FindMarker(k.marker);
        const int            wall = mk ? RowWall(sim, *mk) : -1;
        char                 name[96];
        std::snprintf(name, sizeof name, "%s %s", k.marker, k.weapon == WeaponModel::None ? "empty-handed" : k.weapon == WeaponModel::Pistol ? "pistol" : "rifle");
        r.prefix = name;
        r.True("the wall is found", wall >= 0);
        if (wall < 0) continue;
        Character& p = sim.Player();
        if (k.weapon != WeaponModel::None) sim.GiveWeapon(p, k.weapon, true);
        Run(sim, 1.2f, nullptr);
        Recorder rec;
        float    settled = -1.0f;
        Into     into;
        sim.Step(Press(), kDt);
        Run(sim, 2.5f, nullptr, &rec, [&](float t) {
            if (settled < 0.0f && p.Cover().phase == CoverPhase::Hold) settled = t;
            if (t > 0.3f) into.Add(sim, p, wall);
        });
        const CoverStatus& cv   = p.Cover();
        const float        face = mk->pos.z - 0.55f;
        const float        turn = Degrees(std::abs(AngleDiff(YawOf(cv.normal), YawOf(p.Forward()))));
        std::printf("##   %-22s %s %s, settled in %.2f s, clip %s, feet %.3f m off the face, back %.3f m off it, turned %.1f deg off the wall's normal, into the wall %.3f (arms %.3f%s%s), crouched %d\n", name,
                    cv.on ? "in cover" : "NOT in cover", ToString(cv.phase), settled, p.Debug().clipName.c_str(), p.Position().z - face, cv.gap, turn, into.body, into.arms,
                    into.where.empty() ? "" : "; most: ", into.where.c_str(), p.Crouched() ? 1 : 0);
        r.True("in cover", cv.on && cv.phase == CoverPhase::Hold);
        r.Max("... settled in it after", settled < 0.0f ? 9.0f : settled, 1.6f, "s");
        r.True("... low behind it as tall as it is", cv.low == k.low);
        r.True("... crouched behind a low one, standing behind a high one", p.Crouched() == k.low);
        r.True("... its clips", Starts(p.Debug().clipName, k.slot));
        r.True("... with the pistol's arms", k.weapon != WeaponModel::Pistol || p.Debug().clipName.find("1h arms") != std::string::npos);
        r.Max("... facing out of the wall, off by", turn, 8.0f, "deg");
        r.Near("... feet off the face", p.Position().z - face, 0.335f, 0.05f, "m");
        r.Min("... back off the face, as posed", cv.gap, -0.01f, "m");
        r.Max("... back off the face, as posed (at most)", cv.gap, 0.12f, "m");
        r.Max("... trunk, head and legs into the wall", into.body, 0.02f, "m");
        r.Max("... arms into the wall", into.arms, 0.04f, "m");
        r.Max("... pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Info("... pose accel max", rec.poseAccel.Max(), "rad/s2");
        r.True("... no NaN", rec.nanFrames == 0);
    }
    r.prefix.clear();
}

// A long wall across the track, the body in cover at its middle. Returns the wall.
int IntoLongWall(Simulation& sim, Report& r, float height, float width, WeaponModel weapon) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.2f, nullptr);
    Character&      p     = sim.Player();
    const glm::vec3 start = p.Position();
    const glm::vec3 along = SafeNormalize(Flatten(p.Forward()), kFwd);
    const int       wall  = AddWall(sim, start, along, 0.8f, width, height);
    if (weapon != WeaponModel::None) sim.GiveWeapon(p, weapon, true);
    Run(sim, 1.0f, nullptr);
    sim.Step(Press(), kDt);
    Run(sim, 2.0f, nullptr);
    r.True("in cover at the long wall", p.InCover() && p.Cover().phase == CoverPhase::Hold);
    return wall;
}

void Slide(Simulation& sim, Report& r) {
    for (int low = 0; low < 2; ++low) {
        r.prefix         = low ? "low wall" : "high wall";
        const float h    = low ? 1.1f : 2.2f;
        const int   wall = IntoLongWall(sim, r, h, 6.0f, WeaponModel::Rifle);
        Character&  p    = sim.Player();
        const glm::vec3 t = glm::cross(kUp, p.Cover().normal);
        const glm::vec3 mid = p.Position();
        // Right (as seen facing the wall: the camera looks at it), then left, then still.
        Recorder rec, still, steady;  // (steady: walking on one clip for 0.4 s)
        float    most = 0.0f, endR = 0.0f, endL = 0.0f;
        bool     cornerR = false, cornerL = false, lostOnWay = false;
        Into     into;
        Run(sim, 3.0f, [](float) { return Move(0.0f, 1.0f); }, &rec, [&](float) {
            if (p.Cover().phase == CoverPhase::Move && p.Cover().clipFor > 0.4f) steady.Sample(p);
            most = std::max(most, glm::dot(p.Velocity(), t));
            lostOnWay |= !p.InCover();
            into.Add(sim, p, wall);
        });
        Run(sim, 0.6f, nullptr, &still);
        endR    = glm::dot(p.Position() - mid, t);
        cornerR = p.Cover().corner && p.Cover().side == 1 && Starts(p.Debug().clipName, low ? "cover_2h_low_corner_r" : "cover_2h_high_corner_r");
        std::printf("##   %-10s right: fastest %.2f m/s, stopped %.2f m from the middle (the end at 3.00), edge %.2f, clip %s\n", r.prefix.c_str(), most, endR, p.Cover().edge[1], p.Debug().clipName.c_str());
        Run(sim, 4.0f, [](float) { return Move(0.0f, -1.0f); }, &rec, [&](float) {
            if (p.Cover().phase == CoverPhase::Move && p.Cover().clipFor > 0.4f) steady.Sample(p);
            lostOnWay |= !p.InCover();
            into.Add(sim, p, wall);
        });
        Run(sim, 0.6f, nullptr, &still);
        endL    = glm::dot(p.Position() - mid, t);
        cornerL = p.Cover().corner && p.Cover().side == 0 && Starts(p.Debug().clipName, low ? "cover_2h_low_corner_l" : "cover_2h_high_corner_l");
        std::printf("##   %-10s left: stopped %.2f m from the middle, edge %.2f, clip %s\n", r.prefix.c_str(), endL, p.Cover().edge[0], p.Debug().clipName.c_str());
        r.True("stayed in cover all along", !lostOnWay && p.InCover());
        r.Near("fastest along it", most, p.tuning.coverSpeed, 0.25f, "m/s");
        r.Near("stopped short of the right end", endR, 2.7f, 0.15f, "m");
        r.True("... on the right corner idle", cornerR);
        r.Near("stopped short of the left end", endL, -2.7f, 0.15f, "m");
        r.True("... on the left corner idle", cornerL);
        r.Max("foot slide p95, sliding", rec.slide.Pct(0.95f), 0.35f, "m/s");
        r.Max("foot slide p95, sliding on one clip", steady.slide.Pct(0.95f), 0.25f, "m/s");
        r.Max("foot slide p95, still", still.slide.Pct(0.95f), 0.05f, "m/s");
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
        if (!into.where.empty()) std::printf("##   %-10s furthest into the wall: %s\n", r.prefix.c_str(), into.where.c_str());
        r.Max("trunk, head and legs into the wall", into.body, 0.02f, "m");
        r.Max("arms into the wall", into.arms, 0.05f, "m");
        sim.Physics().RemoveBody(wall);
    }
    r.prefix.clear();
}

void Peek(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        float       height;
        bool        blind, end;  // end: slid to the right end of the wall first
    };
    const Case cases[] = {
        {"over low cover", 1.1f, false, false},
        {"blind over low cover", 1.1f, true, false},
        {"round the end of high cover", 2.2f, false, true},
        {"aimed in the middle of high cover", 2.2f, false, false},
    };
    for (const Case& k : cases) {
        r.prefix        = k.name;
        const int  wall = IntoLongWall(sim, r, k.height, 4.0f, WeaponModel::Rifle);
        Character& p    = sim.Player();
        if (k.end) Run(sim, 2.0f, [](float) { return Move(0.0f, 1.0f); });
        Run(sim, 0.5f, nullptr);
        const glm::vec3 spot = p.Position();
        const glm::vec3 t    = glm::cross(kUp, p.Cover().normal);
        Recorder        rec;
        bool            peeked = false, blind = false, crouchedUp = false, aimed = false;
        float           out = 0.0f, headUp = 0.0f, inWall = 0.0f;
        Run(sim, 1.5f, [&](float) {
            PlayerControls c;
            c.aim       = true;
            c.fire      = false;
            c.crouch    = false;
            c.blindFire = k.blind;
            return c;
        }, &rec, [&](float tt) {
            peeked |= p.Cover().phase == CoverPhase::Peek;
            blind |= p.Cover().blind;
            if (tt > 1.0f) {
                aimed      = aimed || p.Aiming();
                crouchedUp = p.Crouched();
                out        = std::max(out, glm::dot(p.Position() - spot, t));
                headUp     = p.HeadWorld().y - p.Position().y;
                inWall     = std::max(inWall, p.Metrics().muzzleInWall);
            }
        });
        const bool  stillIn = p.InCover();
        const char* why     = p.Cover().why.c_str();
        // Let go: back as it was.
        float back = -1.0f;
        Run(sim, 2.0f, nullptr, &rec, [&](float tt) {
            if (back < 0.0f && p.InCover() && p.Cover().phase == CoverPhase::Hold) back = tt;
        });
        const float home = glm::length(Flatten(p.Position() - spot));
        std::printf("##   %-34s peeked %d blind %d aimed %d crouched %d, out %.2f m, head %.2f m up, muzzle in the wall %.3f | in cover %d (%s); back in %.2f s, %.2f m from where it was, crouched %d\n", k.name, peeked, blind,
                    aimed, crouchedUp, out, headUp, inWall, stillIn, why, back, home, p.Crouched());
        if (std::strstr(k.name, "middle")) {
            // Nothing to look round: off the wall, aiming as anywhere.
            r.True("left cover to aim", !stillIn && std::strcmp(why, "aimed away from an end") == 0);
        } else {
            r.True("looked out", peeked && stillIn);
            r.True("... aimed", aimed || k.blind);
            r.True("... blind only when asked", blind == k.blind);
            if (k.height < 1.5f) {
                r.True("... crouched only blind", crouchedUp == k.blind);
                if (!k.blind) r.Min("... head over the top", headUp, k.height + 0.1f, "m");
            } else {
                r.Min("... out past the end", out, 0.3f, "m");
            }
            r.Max("... muzzle in the wall", inWall, 0.03f, "m");
            r.Max("back in cover after", back < 0.0f ? 9.0f : back, 1.6f, "s");
            r.Max("... where it was", home, 0.12f, "m");
            r.True("... crouched again behind low cover", p.Crouched() == (k.height < 1.5f));
        }
        if (k.blind) {
            // The same raise out of cover's way: crouched in the open facing the same wall as far
            // off it, fired blind over it (the raise over a top is the weapon's, not the cover's).
            const glm::vec3 n = p.Cover().normal;
            p.LeaveCover("test");
            sim.TeleportPlayer(spot, YawOf(-n));
            Run(sim, 1.2f, [](float) {
                PlayerControls c;
                c.crouch = true;
                return c;
            });
            Recorder open;
            Run(sim, 1.5f, [&](float) {
                PlayerControls c;
                c.crouch = c.aim = c.blindFire = true;
                return c;
            }, &open);
            Run(sim, 2.0f, [](float) {  // (and let go, as in cover)
                PlayerControls c;
                c.crouch = true;
                return c;
            }, &open);
            std::printf("##   %-34s in cover: pose accel p99 %.0f max %.0f; in the open, crouched facing it: p99 %.0f max %.0f\n", k.name, rec.poseAccel.Pct(0.99f), rec.poseAccel.Max(), open.poseAccel.Pct(0.99f),
                        open.poseAccel.Max());
            // (In cover it also turns round to the wall and back, which the open's does not.)
            r.Max("pose accel p99, over the open's", rec.poseAccel.Pct(0.99f) - open.poseAccel.Pct(0.99f), 500.0f, "rad/s2");
        } else {
            r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        }
        r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
        sim.Physics().RemoveBody(wall);
    }
    r.prefix.clear();
}

void Leave(Simulation& sim, Report& r) {
    for (int how = 0; how < 3; ++how) {
        const char* names[] = {"the key again", "the stick away from the wall", "a jump over low cover"};
        r.prefix            = names[how];
        const int  wall     = IntoLongWall(sim, r, how == 2 ? 1.0f : 2.2f, 4.0f, WeaponModel::None);
        Character& p        = sim.Player();
        Recorder   rec;
        bool       vaulted = false;
        const int  left0   = p.Cover().left;
        Run(sim, how == 2 ? 3.0f : 1.5f, [&](float t) {  // (the jump: round to it, then over it)
            PlayerControls c = how == 1 ? Move(-1.0f) : PlayerControls{};
            c.cover          = how == 0 && t < kDt * 0.5f;
            c.jump           = how == 2 && t < kDt * 0.5f;
            return c;
        }, &rec, [&](float) { vaulted |= p.State() == BodyState::Action; });
        std::printf("##   %-28s in cover %d, left %d (%s), state %s, vaulted %d (traverse: %s)\n", names[how], p.InCover(), p.Cover().left - left0, p.Cover().why.c_str(), ToString(p.State()), vaulted,
                    p.Traversal().why.c_str());
        r.True("out of cover", !p.InCover() && p.Cover().left == left0 + 1);
        r.True("... why", p.Cover().why == (how == 0 ? "let go" : how == 1 ? "walked away" : "jumped"));
        if (how == 2) r.True("... over it", vaulted);
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
        sim.Physics().RemoveBody(wall);
    }
    r.prefix.clear();
}

void Refused(Simulation& sim, Report& r) {
    for (int how = 0; how < 4; ++how) {
        const char* names[] = {"nothing in reach", "a wall too short", "a post too narrow", "cover off"};
        const char* whys[]  = {"nothing in reach", "too short", "too narrow", "cover is off"};
        r.prefix            = names[how];
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.2f, nullptr);
        Character&      p     = sim.Player();
        const glm::vec3 start = p.Position();
        const glm::vec3 along = SafeNormalize(Flatten(p.Forward()), kFwd);
        int             wall  = -1;
        if (how == 1) wall = AddWall(sim, start, along, 0.8f, 3.0f, 0.8f);
        if (how == 2) wall = AddWall(sim, start, along, 0.8f, 0.2f, 2.2f, 0.2f);
        if (how == 3) wall = AddWall(sim, start, along, 0.8f, 3.0f, 2.2f);
        p.tuning.cover = how != 3;
        Run(sim, 0.5f, nullptr);
        const int refused0 = p.Cover().refused;
        sim.Step(Press(), kDt);
        Run(sim, 1.0f, nullptr);
        std::printf("##   %-18s in cover %d, refused %d: %s; at %.2f m from where it stood\n", names[how], p.InCover(), p.Cover().refused - refused0, p.Cover().why.c_str(), glm::length(p.Position() - start));
        r.True("not in cover", !p.InCover() && p.Cover().refused == refused0 + 1);
        r.True("... why", p.Cover().why == whys[how]);
        r.Max("... stood where it was", glm::length(Flatten(p.Position() - start)), 0.05f, "m");
        p.tuning.cover = true;
        if (wall >= 0) sim.Physics().RemoveBody(wall);
    }
    r.prefix.clear();
}

void Lost(Simulation& sim, Report& r) {
    const int  wall = IntoLongWall(sim, r, 2.2f, 6.0f, WeaponModel::Rifle);
    Character& p    = sim.Player();
    Recorder   rec;
    bool       removed = false;
    Run(sim, 2.5f, [](float) { return Move(0.0f, 1.0f); }, &rec, [&](float t) {
        if (!removed && t > 0.6f) sim.Physics().RemoveBody(wall), removed = true;
    });
    std::printf("##   wall taken away mid-slide: in cover %d, lost %d (%s), state %s, speed %.2f m/s\n", p.InCover(), p.Cover().lost, p.Cover().why.c_str(), ToString(p.State()), glm::length(Flatten(p.Velocity())));
    r.True("out of cover", !p.InCover() && p.Cover().lost == 1 && p.Cover().why == "cover lost");
    r.True("... on its feet", p.State() == BodyState::Locomotion);
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
    r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
}

// Three light rounds in the chest, crouched in the open: whether the body keeps its feet (in
// cover it should do as it does here).
bool KeepsFeetCrouched(Simulation& sim) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Character& p = sim.Player();
    sim.GiveWeapon(p, WeaponModel::Rifle, true);
    PlayerControls crouch;
    crouch.crouch = true;
    Run(sim, 1.5f, [&](float) { return crouch; });
    Run(sim, 2.0f, [&](float) { return crouch; }, nullptr, [&](float t) {
        const int k = static_cast<int>(t / 0.3f);
        if (k < 3 && std::abs(t - 0.3f * static_cast<float>(k)) < 0.5f * kDt) {
            HitInfo h;
            h.part = Ragdoll::Torso, h.point = p.ChestWorld(), h.dir = -p.Forward(), h.impulse = 6.0f, h.damage = 15.0f;
            p.OnHit(h);
        }
    });
    std::printf("##   three rounds crouched in the open: state %s, health %.0f\n", ToString(p.State()), p.Health());
    return p.State() == BodyState::Locomotion;
}

void Hurt(Simulation& sim, Report& r) {
    const bool keeps = KeepsFeetCrouched(sim);
    for (int how = 0; how < 3; ++how) {
        const char* names[] = {"three rounds", "one that knocks it down", "killed"};
        r.prefix            = names[how];
        const int  wall     = IntoLongWall(sim, r, 1.1f, 4.0f, WeaponModel::Rifle);
        Character& p        = sim.Player();
        Recorder   rec;
        const int  rounds = how == 0 ? 3 : how == 1 ? 1 : 0;
        Run(sim, 2.0f, nullptr, &rec, [&](float t) {
            const int k = static_cast<int>(t / 0.3f);
            if (k < rounds && std::abs(t - 0.3f * static_cast<float>(k)) < 0.5f * kDt) {
                HitInfo h;
                h.part    = Ragdoll::Torso;
                h.point   = p.ChestWorld();
                h.dir     = p.Cover().normal;  // (from beyond the wall)
                h.impulse = how == 0 ? 6.0f : 60.0f;
                h.damage  = how == 0 ? 15.0f : 500.0f;
                p.OnHit(h);
            }
            if (how == 2 && std::abs(t - 0.3f) < 0.5f * kDt) p.SetHealth(0.0f);
        });
        std::printf("##   %-24s in cover %d (%s), state %s, health %.0f\n", names[how], p.InCover(), p.Cover().why.c_str(), ToString(p.State()), p.Health());
        if (how == 0 && keeps) {
            r.True("still in cover, as it keeps its feet in the open", p.InCover() && p.State() == BodyState::Locomotion);
            r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        } else if (how == 0) {
            r.True("down as in the open, out of cover", !p.InCover() && p.Cover().why == "off its feet");
        } else {
            r.True("down, out of cover", !p.InCover() && p.State() != BodyState::Locomotion && p.Cover().why == "off its feet");
        }
        r.True("no NaN", rec.nanFrames == 0);
        sim.Physics().RemoveBody(wall);
    }
    r.prefix.clear();
}

void Switch(Simulation& sim, Report& r) {
    const int  wall = IntoLongWall(sim, r, 2.2f, 4.0f, WeaponModel::None);
    Character& p    = sim.Player();
    sim.GiveWeapon(p, WeaponModel::Pistol, false);
    sim.GiveWeapon(p, WeaponModel::Rifle, false);
    struct Step {
        int         equip;
        const char* clip;
        bool        arms;
    };
    const Step steps[] = {{1, "cover_u_high_", true}, {2, "cover_2h_high_", false}, {0, "cover_u_high_", false}};
    for (const Step& s : steps) {
        Recorder rec;
        r.prefix = s.equip == 1 ? "pistol out" : s.equip == 2 ? "rifle out" : "put away";
        Run(sim, 2.5f, [&](float t) {
            PlayerControls c;
            if (t < 0.5f * kDt) c.equip = s.equip;
            return c;
        }, &rec);
        std::printf("##   %-10s in cover %d, holding %d, clip %s, pose accel p99 %.0f max %.0f\n", r.prefix.c_str(), p.InCover(), static_cast<int>(p.Equipped()), p.Debug().clipName.c_str(), rec.poseAccel.Pct(0.99f),
                    rec.poseAccel.Max());
        r.True("still in cover", p.InCover());
        r.True("... the clips for what is in hand", Starts(p.Debug().clipName, s.clip) && (p.Debug().clipName.find("1h arms") != std::string::npos) == s.arms);
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
    }
    r.prefix.clear();
    sim.Physics().RemoveBody(wall);
}

// Aimed from the end of high cover: the camera over the shoulder on that end's side of the picture.
void Shoulder(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        float       slide;    // stick along the wall first (+1 right, -1 left, as the camera sees it)
        float       stick;    // stick held while aiming
        float       turn;     // deg the camera is turned before aiming (90: it looks along the wall)
        int         wantSide; // the end it should look out of (0 left, 1 right)
    };
    const Case cases[] = {
        {"right end", 1.0f, 0.0f, 0.0f, 1},
        {"left end", -1.0f, 0.0f, 0.0f, 0},
        {"right end, stick to the closed side", 1.0f, -1.0f, 0.0f, 1},
        {"left end, stick to the closed side", -1.0f, 1.0f, 0.0f, 0},
        {"left end, camera along the wall", -1.0f, 0.0f, 90.0f, 0},
    };
    for (const Case& k : cases) {
        r.prefix        = k.name;
        const int  wall = IntoLongWall(sim, r, 2.2f, 4.0f, WeaponModel::Rifle);
        Character& p    = sim.Player();
        ThirdPersonCamera& cam = sim.Camera();
        Run(sim, 2.0f, [&](float) { return Move(0.0f, k.slide); });
        Run(sim, 0.5f, nullptr);
        if (k.turn != 0.0f) {
            Run(sim, 0.5f, [&](float) {
                PlayerControls c;
                c.lookYaw = Radians(k.turn) / 0.5f * kDt;
                return c;
            });
            Run(sim, 0.3f, nullptr);
        }
        const glm::vec3 spot  = p.Position();
        const glm::vec3 t     = glm::cross(kUp, p.Cover().normal);
        const glm::vec3 open  = k.wantSide == 1 ? t : -t;
        const float     before = cam.Shoulder();
        // The open end's side as the camera sees it (seen from along the wall: the side it had).
        const float seen = glm::dot(open, cam.FlatRight());
        const float want = std::abs(seen) > 0.25f ? (seen > 0.0f ? 1.0f : -1.0f) : (before >= 0.0f ? 1.0f : -1.0f);
        bool        peeked = false, stillIn = true;
        int         flips = 0, side = -1;
        float       shoulder = 0.0f, out = 0.0f, inWall = 0.0f, lastSign = before >= 0.0f ? 1.0f : -1.0f;
        Run(sim, 1.5f, [&](float) {
            PlayerControls c = Move(0.0f, k.stick);
            c.aim            = true;
            return c;
        }, nullptr, [&](float tt) {
            peeked |= p.Cover().phase == CoverPhase::Peek;
            stillIn = stillIn && p.InCover();
            if (p.Cover().phase == CoverPhase::Peek) side = p.Cover().side;
            const float sg = cam.Shoulder() >= 0.0f ? 1.0f : -1.0f;
            if (std::abs(cam.Shoulder()) > 0.05f && sg != lastSign) ++flips, lastSign = sg;
            if (tt > 1.0f) {
                shoulder = cam.Shoulder();
                out      = std::max(out, glm::dot(p.Position() - spot, open));
                inWall   = std::max(inWall, p.Metrics().muzzleInWall);
            }
        });
        // Let go, then off the wall: back over the right shoulder.
        Run(sim, 2.0f, nullptr);
        const float held = cam.Shoulder();
        sim.Step(Press(), kDt);
        Run(sim, 2.0f, nullptr);
        const bool  left  = !p.InCover();
        const float after = cam.Shoulder();
        std::printf("##   %-38s peeked %d out of the %s end (want %s), out %.2f m, shoulder %+.2f m (want %s) after %d flips, muzzle in the wall %.3f | let go %+.2f, off the wall %d %+.2f\n", k.name,
                    peeked && stillIn, side == 1 ? "right" : side == 0 ? "left" : "no", k.wantSide == 1 ? "right" : "left", out, shoulder, want > 0.0f ? "right" : "left", flips, inWall, held, left, after);
        r.True("looked out, still in cover", peeked && stillIn);
        r.True("... out of the open end", side == k.wantSide);
        r.Min("... out past it", out, 0.3f, "m");
        r.Min("camera on the open end's side", shoulder * want, 0.3f, "m");
        r.Max("... changed side at most once", static_cast<float>(flips), 1.0f, "");
        r.Max("... muzzle in the wall", inWall, 0.03f, "m");
        r.Min("let go: still on that side", held * want, 0.2f, "m");
        r.True("off the wall", left);
        r.Min("... over the right shoulder again", after, 0.2f, "m");
        sim.Physics().RemoveBody(wall);
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> CoverScenarios() {
    return {
        {"cover_take", Take},       {"cover_slide", Slide},   {"cover_peek", Peek}, {"cover_leave", Leave},
        {"cover_refused", Refused}, {"cover_lost", Lost},     {"cover_hurt", Hurt}, {"cover_switch", Switch},
        {"cover_shoulder", Shoulder},
    };
}

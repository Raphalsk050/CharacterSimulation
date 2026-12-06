// What a round does on its way, in the shooting lab (LOCO_LEVEL=range, world/RangeLevel.cpp), and
// what it leaves behind. Checked without drawing:
//   - shots_through: through two boards to the wall behind; glass then a wall; a board met nearly
//     edge on (it glances off) and at 20 degrees (it goes through); a row of eight boards (a
//     pistol's round is spent in the sixth, a rifle's goes through all, a pellet stops in the
//     third); a car's two sides (a pistol's round through the near one only, a rifle's through
//     both); with going through turned off, every round stops where it strikes.
//   - shots_break: a pane broken where it is struck and again where it is struck next; a round
//     through the hole it made breaks nothing; a plank that takes four rounds and breaks on the
//     fifth; a board cut from the edge it is held by falls; pieces capped and settling; the marks
//     on what came away go with it.
//   - shots_trails: a trail along the whole of a round's way, there from the muzzle to where it
//     ended and fading from the muzzle end; bent where the round was turned; capped in number.
//   - shots_marks: holes in sight drawn whatever way the eye turns, however many lie about; the
//     oldest out of sight give way first; one in sight that has to go fades out; and the engine's
//     cells list every mark where it is seen.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "TestKit.h"
#include "world/Ballistics.h"
#include "world/Breakables.h"
#include "world/Marks.h"
#include "world/Props.h"
#include "world/Tracers.h"

#include <engine/renderer/SceneRenderer.h>
#include <gtc/matrix_transform.hpp>

using namespace kit;
using namespace loco;

namespace {

std::unique_ptr<Simulation> Range(Report& r, bool through = true) {
    auto        sim = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level            = "range";
    opt.spawnNpcs        = false;
    opt.spawnProps       = false;
    opt.bulletsGoThrough = through;
    if (!sim->Init(opt, &err)) {
        r.True(("the range loads: " + err).c_str(), false);
        return nullptr;
    }
    Run(*sim, 0.3f, nullptr);
    return sim;
}

// One round, and what its way gave (the events it made, in order).
std::vector<SimEvent> FireAt(Simulation& sim, const glm::vec3& from, const glm::vec3& dir, WeaponModel model) {
    BulletShot s;
    s.shooter        = -1;
    s.from           = from;
    s.dir            = glm::normalize(dir);
    s.weapon         = PropLibrary::Weapon(model).weapon;
    const size_t was = sim.Events().size();
    sim.Fire(s);
    return std::vector<SimEvent>(sim.Events().begin() + static_cast<std::ptrdiff_t>(was), sim.Events().end());
}

struct Way {
    std::vector<SimEvent> impacts, passes;
    int                   exits = 0;
    const SimEvent*       last() const { return impacts.empty() ? nullptr : &impacts.back(); }
};
Way Read(const std::vector<SimEvent>& ev) {
    Way w;
    for (const SimEvent& e : ev) {
        if (e.type == SimEvent::Impact) w.impacts.push_back(e), w.exits += e.side == 1 ? 1 : 0;
        if (e.type == SimEvent::Pass) w.passes.push_back(e);
    }
    return w;
}
// Where it stopped: the last place it struck that it did not come out of.
float StopZ(const Way& w) { return w.last() ? w.last()->a.z : 1e9f; }

void ShotsThrough(Simulation&, Report& r) {
    auto sim = Range(r);
    if (!sim) return;
    const glm::vec3 fwd(0.0f, 0.0f, 1.0f);
    const float     pistol = MuzzleEnergy(PropLibrary::Weapon(WeaponModel::Pistol).weapon);
    const float     board  = InfoOf(Matter::Wood).joulesPerMm * 25.0f;

    // Lane A: two boards of pine 25 mm thick, then the wall.
    {
        const Way w = Read(FireAt(*sim, {0.0f, 1.2f, 0.0f}, fwd, WeaponModel::Pistol));
        std::printf("##   two boards: %zu impacts, %zu legs after the first, stopped at z %.3f\n", w.impacts.size(), w.passes.size(), StopZ(w));
        r.Near("two boards: places struck (in and out of each, then the wall)", static_cast<float>(w.impacts.size()), 5.0f, 0.0f);
        r.Near("... holes where it came out", static_cast<float>(w.exits), 2.0f, 0.0f);
        r.True("... the first is in wood, the last in the wall", !w.impacts.empty() && w.impacts.front().matter == static_cast<int>(Matter::Wood) && w.last()->matter == static_cast<int>(Matter::Hard));
        r.Near("... where it stopped: the wall's face (z)", StopZ(w), 12.0f, 0.02f, "m");
        if (w.last()) r.Max("... how far off its line it came to the wall", glm::length(glm::vec2(w.last()->a.x, w.last()->a.y - 1.2f)), 0.3f, "m");
        if (!w.passes.empty()) r.Near("... its energy past the second board (share of the muzzle's)", w.passes.back().value, (pistol - 2.0f * board) / pistol, 0.01f);
    }
    // Going through turned off: it stops in the first board, as rounds used to.
    {
        auto stiff = Range(r, false);
        if (stiff) {
            const Way w = Read(FireAt(*stiff, {0.0f, 1.2f, 0.0f}, fwd, WeaponModel::Rifle));
            r.Near("going through off: a rifle's round, places struck", static_cast<float>(w.impacts.size()), 1.0f, 0.0f);
            r.Near("... stopped at the first board's face", StopZ(w), 5.9875f, 0.01f, "m");
            r.Near("... legs after the first", static_cast<float>(w.passes.size()), 0.0f, 0.0f);
        }
    }
    // Lane B: a pane of glass, then the wall.
    {
        const int pane   = sim->Breaks().FindPanel("glass_wall");
        const int before = static_cast<int>(sim->Breaks().Breaks().size());
        const Way w      = Read(FireAt(*sim, {4.0f, 1.3f, 0.0f}, fwd, WeaponModel::Pistol));
        r.True("glass then a wall: the pane is in the level", pane >= 0);
        r.True("... first struck: glass", !w.impacts.empty() && w.impacts.front().matter == static_cast<int>(Matter::Glass));
        r.Near("... where: the pane's face", w.impacts.empty() ? 0.0f : w.impacts.front().a.z, 6.0f, 0.01f, "m");
        r.Min("... the pane broke", static_cast<float>(static_cast<int>(sim->Breaks().Breaks().size()) - before), 1.0f);
        r.Near("... and the round went on to the wall (z)", StopZ(w), 10.0f, 0.02f, "m");
    }
    // Lane C: a board turned 8 degrees off the lane: met at 8 degrees it glances off; at 20 it goes
    // through.
    {
        const Way w = Read(FireAt(*sim, {8.0f, 1.2f, 0.0f}, fwd, WeaponModel::Rifle));
        r.True("a board met at 8 degrees: struck", !w.impacts.empty() && w.impacts.front().matter == static_cast<int>(Matter::Wood));
        r.Near("... not through it (legs after the first)", static_cast<float>(w.passes.size()), 0.0f, 0.0f);
        r.Max("... stopped at the board, short of the wall (z)", StopZ(w), 9.0f, "m");
        const float     a   = glm::radians(-12.0f);
        const glm::vec3 dir(std::sin(a), 0.0f, std::cos(a));
        const Way       w20 = Read(FireAt(*sim, glm::vec3(8.0f, 1.2f, 7.0f) - dir * 7.0f, dir, WeaponModel::Rifle));
        r.Min("met at 20 degrees: through it (legs after the first)", static_cast<float>(w20.passes.size()), 1.0f);
        r.Min("... a hole where it came out", static_cast<float>(w20.exits), 1.0f);
    }
    // Lane D: eight boards a metre apart. Each takes ~88 J of a round.
    {
        const Way p = Read(FireAt(*sim, {12.0f, 1.2f, 0.0f}, fwd, WeaponModel::Pistol));
        std::string left;
        for (const SimEvent& e : p.passes) left += " " + std::to_string(static_cast<int>(e.value * pistol + 0.5f));
        std::printf("##   row: pistol through %d boards, stopped at z %.3f; J left after each:%s\n", p.exits, StopZ(p), left.c_str());
        r.Near("a row of boards: a pistol's round goes through", static_cast<float>(p.exits), 5.0f, 0.0f, "boards");
        r.Near("... and stops in the sixth (its face, z)", StopZ(p), 8.9875f, 0.01f, "m");
        const Way q = Read(FireAt(*sim, {12.0f, 1.0f, 0.0f}, fwd, WeaponModel::Rifle));
        r.Near("... a rifle's goes through all eight", static_cast<float>(q.exits), 8.0f, 0.0f, "boards");
        r.Near("... and on to the wall (z)", StopZ(q), 14.0f, 0.02f, "m");
        const Way s = Read(FireAt(*sim, {12.0f, 1.4f, 0.0f}, fwd, WeaponModel::Shotgun));
        r.Near("... a pellet of buckshot goes through two", static_cast<float>(s.exits), 2.0f, 0.0f, "boards");
        r.Near("... and stops in the third (z)", StopZ(s), 5.9875f, 0.01f, "m");
    }
    // Lane E: a car side on. A pistol's round through the door it meets, not the far one.
    {
        const Way p = Read(FireAt(*sim, {16.8f, 0.85f, 0.0f}, fwd, WeaponModel::Pistol));
        float     car = 1e9f;
        for (const SimEvent& e : p.impacts) car = std::min(car, e.a.z);
        std::printf("##   car: pistol %zu impacts, %zu legs, %d exits, stopped at z %.3f\n", p.impacts.size(), p.passes.size(), p.exits, StopZ(p));
        r.True("a car's side: struck (body or door)", !p.impacts.empty() && (static_cast<BodyKind>(static_cast<int>(p.impacts.front().value + 0.5f)) == BodyKind::Vehicle ||
                                                                          static_cast<BodyKind>(static_cast<int>(p.impacts.front().value + 0.5f)) == BodyKind::VehiclePart));
        r.Min("... a pistol's round goes into it (legs after the first)", static_cast<float>(p.passes.size()), 1.0f);
        r.Max("... but not out of the far side (z where it stopped)", StopZ(p), 9.0f, "m");
        const Way q = Read(FireAt(*sim, {17.2f, 0.85f, 0.0f}, fwd, WeaponModel::Rifle));
        std::printf("##   car: rifle %zu impacts, %d exits, stopped at z %.3f\n", q.impacts.size(), q.exits, StopZ(q));
        r.Min("... a rifle's out of the far side too", static_cast<float>(q.exits), 1.0f);
        r.Near("... and on to the wall (z)", StopZ(q), 13.0f, 0.03f, "m");
    }
}

void ShotsBreak(Simulation&, Report& r) {
    auto sim = Range(r);
    if (!sim) return;
    Breakables&     br = sim->Breaks();
    const glm::vec3 fwd(0.0f, 0.0f, 1.0f);
    auto            breaksOf = [&](int panel) {
        int n = 0;
        for (const auto& b : br.Breaks()) n += b.panel == panel ? 1 : 0;
        return n;
    };

    // A pane: broken where struck, cracked round the hole and still in its frame; again where
    // struck next; not by a round through the hole.
    const int glass = br.FindPanel("glass_a");
    r.True("the panes, plank and plywood are in the level", glass >= 0 && br.FindPanel("glass_b") >= 0 && br.FindPanel("plank") >= 0 && br.FindPanel("plywood") >= 0);
    if (glass < 0) return;
    r.Near("a pane before it is struck: one piece", static_cast<float>(br.Held(glass)), 1.0f, 0.0f);
    const Way first = Read(FireAt(*sim, {22.0f, 1.3f, 0.0f}, fwd, WeaponModel::Pistol));
    r.Near("struck once: broken once", static_cast<float>(breaksOf(glass)), 1.0f, 0.0f);
    if (!br.Breaks().empty()) {
        const auto& b = br.Breaks().back();
        std::printf("##   pane: %d pieces made, %d came away (%d dust), %d still in place\n", b.made, b.loosened, b.dust, br.Held(glass));
        r.Max("... pieces one blow made", static_cast<float>(b.made), static_cast<float>(Breakables::kMostPerBreak));
    }
    r.Min("... cracked, still in its frame (pieces in place)", static_cast<float>(br.Held(glass)), 10.0f);
    r.Min("... some came away (loose)", static_cast<float>(br.Loose()), 3.0f);
    r.Near("... and the round went on to the wall behind (z)", StopZ(first), 14.0f, 0.02f, "m");
    Run(*sim, 1.0f, nullptr);
    Read(FireAt(*sim, {22.3f, 1.6f, 0.0f}, fwd, WeaponModel::Pistol));
    r.Near("struck again where it is still whole: broken twice", static_cast<float>(breaksOf(glass)), 2.0f, 0.0f);
    Run(*sim, 1.0f, nullptr);
    const Way hole = Read(FireAt(*sim, {22.0f, 1.3f, 0.0f}, fwd, WeaponModel::Pistol));
    r.Near("a round through the hole it made: no more breaks", static_cast<float>(breaksOf(glass)), 2.0f, 0.0f);
    r.True("... it meets the wall first", !hole.impacts.empty() && hole.impacts.front().matter == static_cast<int>(Matter::Hard));

    // A plank held at its two ends: four rounds through it hold, the fifth breaks it; both ends
    // stay where they are held. The holes of the four (towards its ends) stay; the fifth's goes
    // with what came away.
    const int plank = br.FindPanel("plank");
    MarkLayer marks;
    for (float dx : {-0.7f, -0.6f, 0.6f, 0.7f}) {
        const Way w = Read(FireAt(*sim, {25.9f + dx, 1.1f, 0.0f}, fwd, WeaponModel::Pistol));
        for (const SimEvent& e : w.impacts) {
            if (e.matter == static_cast<int>(Matter::Wood)) marks.AddBulletHole(e.a, e.normal);
        }
    }
    r.Near("a plank, four pistol rounds through it: still one piece", static_cast<float>(br.Held(plank)), 1.0f, 0.0f);
    r.Near("... broken: never", static_cast<float>(breaksOf(plank)), 0.0f, 0.0f);
    const int  seen = br.Breaks().empty() ? 0 : br.Breaks().back().serial;
    const Way  w5   = Read(FireAt(*sim, {25.9f, 1.1f, 0.0f}, fwd, WeaponModel::Pistol));
    for (const SimEvent& e : w5.impacts) {
        if (e.matter == static_cast<int>(Matter::Wood)) marks.AddBulletHole(e.a, e.normal);
    }
    r.Near("... the fifth breaks it", static_cast<float>(breaksOf(plank)), 1.0f, 0.0f);
    r.Min("... pieces still held at its ends", static_cast<float>(br.Held(plank)), 2.0f);
    const size_t had = marks.Kept().size();
    for (const auto& b : br.Breaks()) {
        if (b.serial <= seen) continue;
        for (const auto& box : b.gone) marks.EraseInside(box.centre, box.rot, box.half);
    }
    int ends = 0, middle = 0;
    for (const Mark& m : marks.Kept()) (std::abs(m.pos.x - 25.9f) > 0.5f ? ends : middle) += 1;
    std::printf("##   plank: holes %zu before the break, %zu after (%d towards the ends)\n", had, marks.Kept().size(), ends);
    r.Near("... the holes towards its ends stay (in and out of four rounds)", static_cast<float>(ends), 8.0f, 0.0f);
    r.Near("... the fifth round's holes went with what came away", static_cast<float>(middle), 0.0f, 0.0f);

    // A board held at the plywood's four edges keeps its outer part, broken at its middle.
    const int ply = br.FindPanel("plywood");
    br.Shatter(ply, br.PanelPose(ply).pos, fwd, 400.0f, sim->Physics());
    r.Min("plywood held all round, shattered at its middle: pieces in place", static_cast<float>(br.Held(ply)), 4.0f);

    // Many blows: no more loose pieces than the cap, each blow within its own.
    int most = 0, worstMade = 0;
    for (int k = 0; k < 40; ++k) {
        const float     u = std::fmod(static_cast<float>(k) * 0.618f, 1.0f), v = std::fmod(static_cast<float>(k) * 0.381f + 0.2f, 1.0f);
        const glm::vec3 at = glm::vec3(23.6f, 1.3f, 6.0f) + glm::vec3((u - 0.5f) * 0.9f, (v - 0.5f) * 1.1f, 0.0f);
        br.Shatter(br.FindPanel("glass_b"), at, fwd, 300.0f, sim->Physics());
        br.Shatter(ply, at + glm::vec3(5.0f, 0.0f, 0.0f), fwd, 300.0f, sim->Physics());
        most      = std::max(most, br.Loose());
        worstMade = std::max(worstMade, br.Breaks().empty() ? 0 : br.Breaks().back().made);
        sim->Step(PlayerControls{}, kDt);
    }
    r.Max("eighty blows: loose pieces at most", static_cast<float>(most), static_cast<float>(Breakables::kMostLoose));
    r.Max("... pieces one blow made, at most", static_cast<float>(worstMade), static_cast<float>(Breakables::kMostPerBreak));

    // They fall and settle: none moving after a while, none through the floor.
    Run(*sim, 6.0f, nullptr);
    float fastest = 0.0f, lowest = 1e9f;
    int   moving  = 0;
    for (const Breakables::Piece& pc : br.Pieces()) {
        if (!pc.loose || pc.body < 0) continue;
        const float     v  = glm::length(sim->Physics().LinearVelocity(pc.body));
        const glm::vec3 at = sim->Physics().GetPose(pc.body).pos;
        fastest            = std::max(fastest, v);
        if (v > 0.05f && moving < 6)
            std::printf("##     moving: %s piece of %.4f m2 at (%.2f, %.3f, %.2f), %.3f m/s, %.2f rad/s, still %.2f s\n", br.Panels()[static_cast<size_t>(pc.panel)].name.c_str(), pc.area, at.x, at.y, at.z, v,
                        glm::length(sim->Physics().AngularVelocity(pc.body)), pc.still);
        moving += v > 0.05f ? 1 : 0;
        lowest = std::min(lowest, at.y);
    }
    std::printf("##   6 s after: %d loose, %d moving, fastest %.3f m/s, lowest %.4f m\n", br.Loose(), moving, fastest, lowest);
    r.Max("6 s after: loose pieces still moving (faster than 5 cm/s)", static_cast<float>(moving), 0.0f);
    r.Min("... the lowest of them (its middle) above the floor", lowest, -0.002f, "m");

    // A board held at one end only, cut through near that end: the rest of it falls.
    LevelPanel shelf;
    shelf.name      = "shelf";
    shelf.center    = {0.0f, 2.0f, 20.0f};
    shelf.size      = {1.2f, 0.3f};
    shelf.thickness = 0.018f;
    shelf.kind      = PanelKind::Board;
    shelf.held      = 1;
    shelf.strength  = -1.0f;
    br.Build({shelf}, sim->Physics());
    br.Shatter(0, {0.0f, 2.0f, 20.0f}, fwd, 250.0f, sim->Physics());
    float beyond = 0.0f;  // m2 of what came away from beyond the cut (x > 0.35 in the board)
    for (const Breakables::Piece& pc : br.Pieces()) beyond += pc.loose && pc.middle.x > 0.35f ? pc.area : 0.0f;
    std::printf("##   shelf: %d in place, %d loose, %.3f m2 came away from beyond the cut\n", br.Held(0), br.Loose(), beyond);
    r.Min("a board held at one end, cut through at its middle: what is beyond comes away", beyond, 0.06f, "m2");
    r.Min("... the end that is held stays (pieces in place)", static_cast<float>(br.Held(0)), 1.0f);
    Run(*sim, 1.0f, nullptr);
    float fell = 0.0f;
    for (const Breakables::Piece& pc : br.Pieces()) fell += pc.loose && br.PoseOf(pc, sim->Physics()).pos.y < 1.0f ? pc.area : 0.0f;
    r.Min("... and falls: what lies more than a metre lower a second later", fell, 0.06f, "m2");
    r.Min("... the held end still there", static_cast<float>(br.Held(0)), 1.0f);
}

void ShotsTrails(Simulation&, Report& r) {
    using SR = se::SceneRenderer;
    auto pieces = [](const Tracers& t) {
        std::vector<SR::ParticleData> out;
        t.Fill(out);
        return out;
    };
    auto distToWay = [](const Tracers::Trail& tr, const glm::vec3& p) {
        float best = 1e9f;
        for (size_t i = 0; i + 1 < tr.points.size(); ++i) {
            const glm::vec3 a = tr.points[i], ab = tr.points[i + 1] - a;
            const float     u = std::clamp(glm::dot(p - a, ab) / std::max(glm::dot(ab, ab), 1e-9f), 0.0f, 1.0f);
            best              = std::min(best, glm::distance(p, a + ab * u));
        }
        return best;
    };
    // A round 60 m at 400 m/s: while it flies, its trail reaches from the muzzle (less the first
    // kStarts) to where it is and no further; once it has struck, the whole way is there at once.
    {
        Tracers t;
        t.Add({{0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 60.0f}}, 400.0f, false);
        r.Near("a round fired: trails", static_cast<float>(t.Trails().size()), 1.0f, 0.0f);
        for (int i = 0; i < 4; ++i) t.Update(0.01f);  // 16 m flown
        const auto& tr = t.Trails()[0];
        r.Max("in flight: nothing beyond the round (20 m)", Tracers::Strength(tr, 20.0f), 0.0f);
        r.Min("... the way behind it there (10 m)", Tracers::Strength(tr, 10.0f), 0.8f);
        r.Max("... nothing at the muzzle (0.5 m)", Tracers::Strength(tr, 0.5f), 0.0f);
        for (int i = 0; i < 12; ++i) t.Update(0.01f);  // 0.16 s: it struck at 0.15
        float weakest = 1.0f;
        for (float s = Tracers::kStarts + 0.1f; s < 60.0f; s += 0.5f) weakest = std::min(weakest, Tracers::Strength(tr, s));
        r.Min("struck: the whole way there at once, its weakest part (the muzzle end)", weakest, 0.4f);
        r.Min("... the far end the brightest", Tracers::Strength(tr, 59.5f), Tracers::Strength(tr, 5.0f));
        // Every part of the way within a drawn piece: no gap from muzzle to end.
        const auto ps     = pieces(t);
        float      gap    = 0.0f;
        int        trails = 0;
        for (const auto& p : ps) trails += static_cast<int>(p.Kind + 0.5f) == SR::kParticleTrail ? 1 : 0;
        for (float s = Tracers::kStarts + 0.5f; s < 59.5f; s += 0.25f) {
            const glm::vec3 at = tr.Along(s);
            float           best = 1e9f;
            for (const auto& p : ps) {
                if (static_cast<int>(p.Kind + 0.5f) != SR::kParticleTrail) continue;
                // A piece: its Position is its head end, drawn back along its Velocity for Streak s.
                const glm::vec3 b = p.Position, a = b - p.Velocity * p.Streak, ab = b - a;
                const float     u = std::clamp(glm::dot(at - a, ab) / std::max(glm::dot(ab, ab), 1e-9f), 0.0f, 1.0f);
                best              = std::min(best, glm::distance(at, a + ab * u));
            }
            gap = std::max(gap, best);
        }
        std::printf("##   trail: %d pieces drawn, widest gap %.3f m\n", trails, gap);
        r.Max("... no part of the way further from a drawn piece than", gap, 0.05f, "m");
        r.Max("... pieces drawn", static_cast<float>(trails), static_cast<float>(Tracers::kMostPieces));
        // Faded: after the trail's life and twice the round's flight (its far end fades as long as
        // its near end did), nothing.
        // Smoke, never light: grey, nothing red, nothing that glows; spread wider and risen as it ages.
        {
            float reddest = 0.0f, glow = 0.0f, thin = 1.0f, wide = 0.0f;
            for (const auto& p : ps) {
                if (static_cast<int>(p.Kind + 0.5f) != SR::kParticleTrail) continue;
                reddest = std::max(reddest, p.Color.r - std::min(p.Color.g, p.Color.b));
                glow    = std::max(glow, p.Glow);
                thin    = std::min(thin, p.Size), wide = std::max(wide, p.Size);
            }
            r.Max("... smoke: the most red over green or blue in a piece", reddest, 0.05f);
            r.Max("... how much a piece glows", glow, 0.0f);
            r.Min("... spread: the oldest piece wider than the newest by", wide - thin, 0.005f, "m");
        }
        // Thinned away: the muzzle end once it has had its life (plus the round's flight), the far end
        // as long after the round got there; then nothing.
        const float muzzleGone = tr.life + tr.Flight() + 0.02f;
        while (tr.age < muzzleGone) t.Update(0.01f);
        r.Min("its life after the shot: still there, faint (its far end)", Tracers::Strength(t.Trails()[0], 59.5f), 0.01f);
        r.Max("... its muzzle end gone", Tracers::Strength(t.Trails()[0], Tracers::kStarts + 0.1f), 0.0f);
        const float gone = t.Trails()[0].Gone();
        for (float a = t.Trails()[0].age; a < gone + 0.01f; a += 0.01f) t.Update(0.01f);
        r.Near("after its life: trails", static_cast<float>(t.Trails().size()), 0.0f, 0.0f);
        r.Near("... pieces drawn", static_cast<float>(pieces(t).size()), 0.0f, 0.0f);
    }
    // A tracer round lasts longer than an ordinary one.
    {
        Tracers t;
        t.Add({{0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 30.0f}}, 800.0f, false);
        t.Add({{1.0f, 1.0f, 0.0f}, {1.0f, 1.0f, 30.0f}}, 800.0f, true);
        for (int i = 0; i < 90; ++i) t.Update(0.01f);
        bool plain = false, tracer = false;
        for (const auto& tr : t.Trails()) (tr.tracer ? tracer : plain) = true;
        r.True("0.9 s after: the tracer's trail still there, the ordinary one's gone", tracer && !plain);
        // (Its head as pale as an ordinary round's: no red.)
        Tracers h;
        h.Add({{0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 60.0f}}, 800.0f, true);
        h.Update(0.03f);
        float headRed = 0.0f;
        for (const auto& p : pieces(h)) {
            if (static_cast<int>(p.Kind + 0.5f) == SR::kParticleTracer) headRed = p.Color.r / std::max(p.Color.g, 1e-3f);
        }
        r.Max("a tracer round's head: red over green (1.19 is a pale yellow)", headRed, 1.25f);
    }
    // Turned where it went through a board: the trail bends there, every piece on the way.
    {
        Tracers t;
        t.Add({{0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 10.0f}, {1.5f, 1.0f, 25.0f}}, 400.0f, false);
        for (int i = 0; i < 8; ++i) t.Update(0.01f);
        const auto& tr  = t.Trails()[0];
        r.Max("a bent way: the point 18 m along it, off the second leg", distToWay(tr, tr.Along(18.0f)), 1e-3f, "m");
        r.Min("... and off the first leg's line", std::abs(tr.Along(18.0f).x), 0.5f, "m");
        float off = 0.0f;
        for (const auto& p : pieces(t)) off = std::max(off, distToWay(tr, p.Position));
        r.Max("... every piece's head on the way", off, 0.02f, "m");
    }
    // Point blank: nothing drawn. Many at once: the oldest go.
    {
        Tracers t;
        t.Add({{0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 1.0f}}, 400.0f, false);
        r.Near("a way of 1 m: trails", static_cast<float>(t.Trails().size()), 0.0f, 0.0f);
        for (int i = 0; i < 300; ++i) t.Add({{0.0f, 1.0f, 0.0f}, {static_cast<float>(i % 7), 1.0f, 80.0f}}, 400.0f, i % 5 == 0);
        r.Max("three hundred at once: trails", static_cast<float>(t.Trails().size()), static_cast<float>(Tracers::kMost));
        t.Update(0.25f);
        r.Max("... pieces drawn", static_cast<float>(pieces(t).size()), static_cast<float>(Tracers::kMost * (Tracers::kMostPieces + 1)));
    }
}

glm::mat4 ViewProj(const glm::vec3& eye, float yawDeg) {
    const float     a = glm::radians(yawDeg);
    const glm::vec3 fwd(std::sin(a), 0.0f, std::cos(a));
    return glm::perspective(glm::radians(60.0f), 16.0f / 9.0f, 0.1f, 100.0f) * glm::lookAt(eye, eye + fwd, glm::vec3(0.0f, 1.0f, 0.0f));
}

void ShotsMarks(Simulation&, Report& r) {
    Level           none;
    const glm::vec3 eye{0.0f, 1.7f, 0.0f};
    // Two walls of 600 holes each, one in front, one behind; the eye turns round on the spot.
    {
        MarkLayer marks;
        for (int i = 0; i < 600; ++i) {
            const float x = -9.0f + 18.0f * static_cast<float>(i % 30) / 29.0f, y = 0.2f + 3.6f * static_cast<float>(i / 30) / 19.0f;
            marks.AddBulletHole({x, y, 10.0f}, {0.0f, 0.0f, -1.0f});
            marks.AddBulletHole({x, y, -10.0f}, {0.0f, 0.0f, 1.0f});
        }
        int   missing = 0, most = 0;
        float least   = 1.0f;
        for (int yaw = 0; yaw < 360; yaw += 5) {
            MarkView v;
            v.eye      = eye;
            v.viewProj = ViewProj(eye, static_cast<float>(yaw));
            v.frustum  = true;
            marks.SetView(v, yaw * 0.05);
            const auto shown = marks.Shown(none, v, se::SceneRenderer::kMaxDecals);
            most             = std::max(most, static_cast<int>(shown.size()));
            for (const Mark& m : marks.Kept()) {
                if (!v.Sees(m.pos, 0.0f)) continue;
                float a = -1.0f;
                for (const Mark& s : shown) a = s.serial == m.serial ? s.color.a / m.color.a : a;
                if (a < 0.0f) ++missing;
                else least = std::min(least, a);
            }
        }
        r.Near("1200 holes, the eye turning round: holes in sight not drawn", static_cast<float>(missing), 0.0f, 0.0f);
        r.Min("... the faintest one in sight (of its full strength)", least, 0.9f);
        r.Max("... marks given to the renderer at most", static_cast<float>(most), static_cast<float>(se::SceneRenderer::kMaxDecals));
    }
    // More in sight than can be drawn: the nearest are, and only the last quarter before the cut fades.
    {
        MarkLayer marks;
        for (int i = 0; i < 1500; ++i) {
            const float x = -8.0f + 16.0f * static_cast<float>(i % 50) / 49.0f, y = 0.2f + 3.6f * static_cast<float>(i / 50) / 29.0f;
            marks.AddBulletHole({x, y, 10.0f + 0.001f * static_cast<float>(i % 7)}, {0.0f, 0.0f, -1.0f});
        }
        MarkView v;
        v.eye      = eye;
        v.viewProj = ViewProj(eye, 0.0f);
        v.frustum  = true;
        marks.SetView(v, 0.0);
        const auto shown = marks.Shown(none, v, se::SceneRenderer::kMaxDecals);
        float      far_  = 0.0f;
        int        faint = 0;
        for (const Mark& m : shown) far_ = std::max(far_, glm::distance(m.pos, eye)), faint += m.color.a < 0.9f ? 1 : 0;
        int nearerLeft = 0;
        for (const Mark& m : marks.Kept()) {
            if (glm::distance(m.pos, eye) >= far_ - 1e-4f || !v.Sees(m.pos, 0.0f)) continue;
            bool in = false;
            for (const Mark& s : shown) in = in || s.serial == m.serial;
            nearerLeft += in ? 0 : 1;
        }
        r.Near("1500 holes in sight: drawn", static_cast<float>(shown.size()), static_cast<float>(se::SceneRenderer::kMaxDecals), 0.0f);
        r.Near("... nearer than the furthest drawn, left out", static_cast<float>(nearerLeft), 0.0f, 0.0f);
        r.Max("... faded (the last quarter before the cut at most)", static_cast<float>(faint), static_cast<float>(se::SceneRenderer::kMaxDecals / 4));
    }
    // Too many: the oldest out of sight give way first, unseen.
    {
        MarkLayer marks;
        MarkView  v;
        v.eye      = eye;
        v.viewProj = ViewProj(eye, 0.0f);
        v.frustum  = true;
        marks.SetView(v, 0.0);
        for (size_t i = 0; i < MarkLayer::kKept; ++i) {
            marks.AddBulletHole({-10.0f + 20.0f * static_cast<float>(i % 64) / 63.0f, 0.2f + 3.6f * static_cast<float>(i / 64) / 31.0f, -10.0f}, {0.0f, 0.0f, 1.0f});
        }
        for (int i = 0; i < 300; ++i) marks.AddBulletHole({-6.0f + 12.0f * static_cast<float>(i % 30) / 29.0f, 0.5f + 2.5f * static_cast<float>(i / 30) / 9.0f, 10.0f}, {0.0f, 0.0f, -1.0f});
        uint32_t oldestBehind = 1u << 30;
        int      front        = 0;
        for (const Mark& m : marks.Kept()) {
            if (m.pos.z < 0.0f) oldestBehind = std::min(oldestBehind, m.serial);
            else ++front;
        }
        r.Near("2048 holes behind the eye, 300 more in front: kept", static_cast<float>(marks.Kept().size()), static_cast<float>(MarkLayer::kKept), 0.0f);
        r.Near("... the 300 in front all kept", static_cast<float>(front), 300.0f, 0.0f);
        r.Near("... the oldest behind that is left (the 300 oldest gave way)", static_cast<float>(oldestBehind), 301.0f, 0.0f);
        r.Near("... fading out (none in sight had to go)", static_cast<float>(marks.Fading()), 0.0f, 0.0f);
    }
    // Every one in sight and still more made: the oldest fade out, over kFadeOut.
    {
        MarkLayer marks;
        MarkView  v;
        v.eye      = eye;
        v.viewProj = ViewProj(eye, 0.0f);
        v.frustum  = true;
        marks.SetView(v, 0.0);
        for (size_t i = 0; i < MarkLayer::kKept + 10; ++i) {
            marks.AddBulletHole({-8.0f + 16.0f * static_cast<float>(i % 64) / 63.0f, 0.2f + 3.6f * static_cast<float>((i / 64) % 32) / 31.0f, 10.0f + 0.01f * static_cast<float>(i / 2048)},
                                {0.0f, 0.0f, -1.0f});
        }
        r.Near("2058 holes, all in sight: fading out", static_cast<float>(marks.Fading()), 10.0f, 0.0f);
        auto strengthOfFirst = [&](double t) {
            marks.SetView(v, t);
            float a = 0.0f;
            for (const Mark& m : marks.Shown(none, v, 4096)) a = m.serial == 1 ? m.color.a : a;
            return a;
        };
        const float a0 = strengthOfFirst(0.0), a1 = strengthOfFirst(0.4), a2 = strengthOfFirst(MarkLayer::kFadeOut + 0.05);
        std::printf("##   the first hole fading: %.2f, %.2f, %.2f\n", a0, a1, a2);
        r.Min("... the first of them at once: still there", a0, 0.95f);
        r.Near("... halfway through its fade: half", a1, 0.5f, 0.1f);
        r.Max("... after it: gone", a2, 0.0f);
        r.Near("... fading out then", static_cast<float>(marks.Fading()), 0.0f, 0.0f);
    }
    // The engine: each mark in sight listed in the cell where its middle is seen (the cell a pixel
    // there reads, include/decals.glsl).
    {
        const glm::mat4 proj = glm::perspective(glm::radians(60.0f), 16.0f / 9.0f, 0.1f, 100.0f);
        const glm::mat4 view = glm::lookAt(eye, eye + glm::vec3(0.3f, -0.1f, 1.0f), glm::vec3(0.0f, 1.0f, 0.0f));
        std::vector<glm::vec4> spheres;
        for (int i = 0; i < 900; ++i) {
            const float t = static_cast<float>(i);
            spheres.push_back({std::sin(t * 1.7f) * 30.0f, std::fmod(t * 0.37f, 5.0f), 2.0f + std::fmod(t * 7.31f, 90.0f), 0.05f + std::fmod(t * 0.13f, 0.3f)});
        }
        std::vector<uint32_t> data;
        const bool            ok = se::SceneRenderer::ClusterSpheres(view, proj, spheres, data);
        r.True("cells for 900 marks", ok);
        constexpr int kX = se::SceneRenderer::kClusterX, kY = se::SceneRenderer::kClusterY, kZ = se::SceneRenderer::kClusterZ;
        int           seen = 0, unlisted = 0;
        for (size_t i = 0; ok && i < spheres.size(); ++i) {
            const glm::vec4 c = proj * view * glm::vec4(glm::vec3(spheres[i]), 1.0f);
            if (c.w <= 0.1f || std::abs(c.x) >= c.w || std::abs(c.y) >= c.w) continue;
            ++seen;
            const float ahead = -(view * glm::vec4(glm::vec3(spheres[i]), 1.0f)).z;
            const int   x     = std::clamp(static_cast<int>((c.x / c.w * 0.5f + 0.5f) * kX), 0, kX - 1);
            const int   y     = std::clamp(static_cast<int>((c.y / c.w * 0.5f + 0.5f) * kY), 0, kY - 1);
            const int   z     = std::clamp(static_cast<int>(std::log(ahead / se::SceneRenderer::kClusterNear) * (kZ / std::log(se::SceneRenderer::kClusterFar / se::SceneRenderer::kClusterNear))), 0, kZ - 1);
            const size_t at   = 2 * static_cast<size_t>(x + kX * (y + kY * z));
            bool         in   = false;
            for (uint32_t k = 0; k < data[at + 1]; ++k) in = in || data[data[at] + k] == i;
            unlisted += in ? 0 : 1;
        }
        r.Min("... marks in sight", static_cast<float>(seen), 200.0f);
        r.Near("... in sight but not in the cell their middle is seen in", static_cast<float>(unlisted), 0.0f, 0.0f);
    }
}

}  // namespace

std::vector<kit::Scenario> ShotScenarios() {
    return {
        {"shots_through", ShotsThrough},
        {"shots_break", ShotsBreak},
        {"shots_trails", ShotsTrails},
        {"shots_marks", ShotsMarks},
    };
}

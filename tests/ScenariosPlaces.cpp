// The two places reached through the pads by the spawn (Level.cpp, AddApartment / AddNightYard):
// a flat by the sea by day, a container yard by night entered through a drain pipe. Measured:
//   - each pad takes the body there and the one inside brings it back, on foot only;
//   - the light each place asks for (day, night) and the lamps it has;
//   - the body moving the way a person does through them: down the hall, stopped by the balcony's
//     glass, ducking through the pipe and unable to stand up in it, standing once out;
//   - the people in them, there and alive.
#include <cmath>
#include <cstdio>
#include <string>

#include "TestKit.h"
#include "world/Level.h"

using namespace kit;

namespace {

const LevelZone* ZoneOf(Simulation& sim, const glm::vec3& p) { return sim.GetLevel().ZoneAt(p); }
std::string      ZoneName(Simulation& sim, const glm::vec3& p) {
    const LevelZone* z = ZoneOf(sim, p);
    return z ? z->name : std::string("gym");
}

// Walks straight ahead until a pad sends the body somewhere (or the time runs out).
bool WalkOntoPad(Simulation& sim, float seconds) {
    const int before = sim.PortalTrips();
    for (float t = 0.0f; t < seconds && sim.PortalTrips() == before; t += kDt) sim.Step(Move(1.0f), kDt);
    Run(sim, 0.5f, nullptr);
    return sim.PortalTrips() > before;
}

float DistanceToMarker(Simulation& sim, const char* name) {
    const Level::Marker* m = sim.GetLevel().FindMarker(name);
    return m ? glm::length(Flatten(sim.Player().Position() - m->pos)) : 1e9f;
}

int CharactersIn(Simulation& sim, const char* zone, int* alive = nullptr) {
    int n = 0;
    if (alive) *alive = 0;
    for (size_t i = 1; i < sim.Characters().size(); ++i) {
        const Character& c = *sim.Characters()[i];
        const LevelZone* z = ZoneOf(sim, c.Position());
        if (!z || z->name != zone) continue;
        ++n;
        if (alive && c.Alive()) ++*alive;
    }
    return n;
}

void Places(Simulation& sim, Report& r) {
    Level& L = sim.GetLevel();

    // --- What the level holds -------------------------------------------------------------
    {
        r.prefix = "level";
        const LevelZone* flat = nullptr;
        const LevelZone* yard = nullptr;
        for (const LevelZone& z : L.zones) {
            if (z.name == "apartment") flat = &z;
            if (z.name == "night_yard") yard = &z;
        }
        r.True("an apartment zone, by day, without bands", flat && !flat->night && !flat->bands);
        r.True("a night yard zone, by night, without bands", yard && yard->night && !yard->bands);
        int flatLamps = 0, yardLamps = 0;
        for (const LevelLight& l : L.lights) {
            const LevelZone* z = L.ZoneAt(l.pos);
            if (z == flat) ++flatLamps;
            if (z == yard) ++yardLamps;
        }
        r.Min("lamps in the apartment", static_cast<float>(flatLamps), 8.0f);
        r.Min("lamps in the night yard", static_cast<float>(yardLamps), 6.0f);
        int pads = 0;
        for (const LevelPortal& p : L.portals) pads += L.FindMarker(p.to) ? 1 : 0;
        r.Near("pads, each leading to a marker", static_cast<float>(pads), 4.0f, 0.0f);
        // ... and one to another level: the police yard. Stood on, it moves nobody: it says which
        // level is asked for, once, for the game to start again there.
        int other = 0;
        for (const LevelPortal& p : L.portals) other += p.to == "level:police" ? 1 : 0;
        r.Near("pads to the police yard", static_cast<float>(other), 1.0f, 0.0f);
        if (const auto* m = L.FindMarker("to_police_pad")) {
            sim.Reset();
            r.True("no level asked for to begin with", sim.LevelAsked().empty());
            sim.TeleportPlayer(m->pos, 0.0f);
            Run(sim, 0.5f, nullptr);
            r.True("standing on it asks for the police yard", sim.LevelAsked() == "level:police");
            r.Max("... and takes the player nowhere", glm::distance(sim.Player().Position(), m->pos), 0.3f, "m");
            sim.Reset();
            r.True("a reset forgets it", sim.LevelAsked().empty());
        } else {
            r.True("the pad to the police yard has a marker on it", false);
        }
        // The two places and the gym must not overlap: each zone is clear of the other and of the
        // gym's spawn.
        r.True("the zones are apart", flat && yard && !flat->Contains(yard->min) && !yard->Contains(flat->min));
        r.True("the spawn is in neither", !L.ZoneAt(L.playerSpawn));
    }

    // --- The apartment ---------------------------------------------------------------------
    {
        r.prefix = "pad to the apartment";
        sim.Reset();
        sim.TeleportPlayer({-2.5f, 0.0f, 4.6f}, 0.0f);  // in front of the blue pad, facing it
        Run(sim, 0.5f, nullptr);
        r.True("stepping on it takes the body away", WalkOntoPad(sim, 4.0f));
        r.True("... through this pad", sim.LastPortal() == "to_apartment");
        r.True("... into the apartment", ZoneName(sim, sim.Player().Position()) == "apartment");
        r.Max("... at its marker (flat distance)", DistanceToMarker(sim, "apartment"), 0.3f, "m");
        r.Near("... standing on its floor (feet)", sim.Player().Position().y, kApartmentFloor, 0.08f, "m");
        r.True("... on its feet", sim.Player().State() == BodyState::Locomotion);

        r.prefix = "apartment hall";
        // Out of the hall (it ends at z 0) and 3 m into the room, past the sideboard, short of the low table.
        const glm::vec3 start = sim.Player().Position();
        for (float t = 0.0f; t < 4.0f && sim.Player().Position().z < 3.0f; t += kDt) sim.Step(Move(1.0f), kDt);
        const glm::vec3 end = sim.Player().Position();
        r.Min("walked out of the hall into the room (z gained)", end.z - start.z, 4.0f, "m");
        r.Max("... straight (x drift)", std::abs(end.x - start.x), 0.3f, "m");
        r.Near("... on the same floor", end.y, kApartmentFloor, 0.08f, "m");
        r.True("... no climb or vault started on the way", sim.Player().Traversal().active == false);

        r.prefix = "apartment balcony";
        sim.TeleportPlayerTo("apartment_balcony");
        Run(sim, 0.5f, nullptr);
        float lowest = 1e9f, furthest = -1e9f;
        Run(sim, 3.0f, [](float) { return Move(1.0f); }, nullptr, [&](float) {
            lowest   = std::min(lowest, sim.Player().Position().y);
            furthest = std::max(furthest, sim.Player().Position().z);
        });
        r.Min("walking into the glass railing: still on the balcony (lowest feet)", lowest, kApartmentFloor - 0.05f, "m");
        r.Max("... held by the glass, 1.05 m ahead of where it started (furthest z)", furthest, sim.GetLevel().FindMarker("apartment_balcony")->pos.z + 1.05f, "m");
        r.True("... no vault over it", sim.Player().Traversal().active == false && sim.Player().State() == BodyState::Locomotion);

        r.prefix = "apartment people";
        Run(sim, 2.0f, nullptr);
        int alive = 0;
        r.Min("people in it", static_cast<float>(CharactersIn(sim, "apartment", &alive)), 1.0f);
        r.Min("... alive", static_cast<float>(alive), 1.0f);

        r.prefix = "pad out of the apartment";
        sim.TeleportPlayerTo("apartment_hall");
        Run(sim, 0.5f, nullptr);
        r.True("the exit pad at the end of the hall takes the body back", WalkOntoPad(sim, 6.0f));
        r.True("... through this pad", sim.LastPortal() == "apartment_exit");
        r.True("... to the test level", ZoneName(sim, sim.Player().Position()) == "gym");
        r.Max("... beside the blue pad, off it (flat distance to its marker)", DistanceToMarker(sim, "apartment_door"), 0.3f, "m");
        const int trips = sim.PortalTrips();
        Run(sim, 2.0f, nullptr);
        r.Near("standing still there sends it nowhere (trips)", static_cast<float>(sim.PortalTrips()), static_cast<float>(trips), 0.0f);
    }

    // --- Only on foot ----------------------------------------------------------------------
    {
        r.prefix = "pad, in the air";
        sim.Reset();
        sim.TeleportPlayer({-2.5f, 0.0f, 5.2f}, 0.0f);
        Run(sim, 0.5f, nullptr);
        const int before = sim.PortalTrips();
        bool      sent   = false, airborne = false;
        // A jump from just short of it, landing on it: nothing while in the air, a trip once down.
        for (float t = 0.0f; t < 2.5f; t += kDt) {
            PlayerControls in = Move(t < 0.6f ? 1.0f : 0.0f);
            in.jump           = t >= 0.2f && t < 0.2f + kDt;
            sim.Step(in, kDt);
            const bool down = sim.Player().State() == BodyState::Locomotion;
            if (!down) airborne = true;
            if (!down && sim.PortalTrips() > before) sent = true;
        }
        r.True("a jump over it leaves the ground", airborne);
        r.True("... sends nobody while in the air", !sent);
    }

    // --- The night yard --------------------------------------------------------------------
    {
        r.prefix = "pad to the night yard";
        sim.Reset();
        sim.TeleportPlayer({2.5f, 0.0f, 4.6f}, 0.0f);
        Run(sim, 0.5f, nullptr);
        r.True("stepping on it takes the body away", WalkOntoPad(sim, 4.0f));
        r.True("... through this pad", sim.LastPortal() == "to_night_yard");
        r.True("... into the night yard", ZoneName(sim, sim.Player().Position()) == "night_yard");
        r.Max("... at its marker, in the chamber (flat distance)", DistanceToMarker(sim, "night_yard"), 0.3f, "m");
        r.Near("... on the chamber's floor (feet)", sim.Player().Position().y, 0.0f, 0.08f, "m");

        const glm::vec3 O{kNightYardX, 0.0f, kNightYardZ};
        Character&      c = sim.Player();

        r.prefix = "pipe, standing";
        sim.TeleportPlayer(O + glm::vec3(0.0f, 0.0f, -1.2f), 0.0f);  // in the chamber, facing the pipe
        Run(sim, 0.5f, nullptr);
        float reach = -1e9f;
        Run(sim, 3.0f, [](float) { return Move(1.0f); }, nullptr, [&](float) { reach = std::max(reach, c.Position().z - O.z); });
        r.Max("walking at the pipe upright: stopped at its mouth (furthest z)", reach, 0.3f, "m");
        r.True("... no climb into it", c.Traversal().active == false);

        r.prefix = "pipe, crouched";
        sim.TeleportPlayer(O + glm::vec3(0.0f, 0.0f, -1.2f), 0.0f);
        Run(sim, 0.5f, nullptr);
        bool  stoodInside = false, refusedStand = false, out = false;
        float tOut = -1.0f, drift = 0.0f;
        int   letGoTicks = 0;
        for (float t = 0.0f; t < 20.0f && !out; t += kDt) {
            const float z = c.Position().z - O.z;
            // Halfway along, the crouch key let go for a second: the body cannot stand up in it.
            const bool letGo = z > 6.0f && letGoTicks < 60;
            if (letGo) ++letGoTicks;
            PlayerControls in = Move(1.0f);
            in.crouch         = !letGo;
            sim.Step(in, kDt);
            const float zz = c.Position().z - O.z;
            if (zz > 0.6f && zz < 12.0f && !c.Crouched()) stoodInside = true;
            if (letGo && c.Crouched()) refusedStand = true;
            drift = std::max(drift, std::abs(c.Position().x - O.x));
            if (zz > 13.4f) {
                out  = true;
                tOut = t;
            }
        }
        r.True("crouched, the body goes through the pipe and out", out);
        // 14.6 m from the chamber to past the headwall, at a crouched walk (no stops on the way).
        if (out) r.Min("... at a crouched walk's pace (mean speed)", 14.6f / std::max(tOut, 0.1f), 0.7f, "m/s");
        r.True("... crouched all the way inside", !stoodInside);
        r.True("... the crouch key let go inside: it stays crouched (no room to stand)", refusedStand && letGoTicks >= 60);
        r.Max("... kept to the pipe's middle (x off its axis)", drift, 0.45f, "m");
        Run(sim, 1.2f, [](float) { return Move(0.0f); });
        r.True("out of the pipe, the key let go: it stands up", !c.Crouched());
        r.Near("... on the yard's ground (feet)", c.Position().y, 0.0f, 0.1f, "m");

        r.prefix = "night yard people";
        Run(sim, 8.0f, nullptr);
        int alive = 0;
        r.Min("people in it", static_cast<float>(CharactersIn(sim, "night_yard", &alive)), 3.0f);
        r.Min("... alive", static_cast<float>(alive), 3.0f);
        float walked = 0.0f;
        for (size_t i = 0; i < sim.Brains().size(); ++i) {
            const NpcBrain& b = sim.Brains()[i];
            const Character& n = *sim.Characters()[i + 1];
            if (b.behaviour != NpcBehaviour::Patrol || ZoneName(sim, b.home) != "night_yard") continue;
            walked = std::max(walked, glm::length(Flatten(n.Position() - b.home)));
        }
        r.Min("the guards walk their rounds (furthest from home)", walked, 2.0f, "m");

        r.prefix = "pad out of the night yard";
        sim.TeleportPlayer(O + glm::vec3(-0.9f, 0.0f, -1.0f), kPi);  // in the chamber, facing the exit pad
        Run(sim, 0.5f, nullptr);
        r.True("the exit pad in the chamber takes the body back", WalkOntoPad(sim, 4.0f));
        r.True("... through this pad", sim.LastPortal() == "night_yard_exit");
        r.True("... to the test level", ZoneName(sim, sim.Player().Position()) == "gym");
        r.Max("... beside the green pad (flat distance to its marker)", DistanceToMarker(sim, "night_yard_door"), 0.3f, "m");
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> PlaceScenarios() {
    return {
        {"places", Places},
    };
}

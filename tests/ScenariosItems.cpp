// Things to work with the interact key (sim/Interactables.cpp), in the apartment: the fridge's
// door, the coffee machine and its mug, the bag and the loot; and the mission made of them.
// Each is measured as a person would do it: the hand reaches the handle before the door moves,
// the door does not pass through the body, the mug stands where the machine put it, the hand
// with the mug comes to the mouth, the bag rides on the back, loot leaves the hand for the bag.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "TestKit.h"
#include "world/Level.h"

using namespace kit;

namespace {

const glm::vec3 kFlat{kApartmentX, kApartmentFloor, 0.0f};

void Use(Simulation& sim) {
    PlayerControls in;
    in.interact = true;
    sim.Step(in, kDt);
}
void DropKey(Simulation& sim) {
    PlayerControls in;
    in.drop = true;
    sim.Step(in, kDt);
}
// Stands the player at `feet` (in the flat's frame) facing `at`, and lets the body settle.
void Stand(Simulation& sim, const glm::vec3& feet, const glm::vec3& at) {
    sim.TeleportPlayer(kFlat + feet, YawOf(Flatten(at - feet)));
    Run(sim, 0.5f, nullptr);
    // Looking at it, as someone about to work it does: what the crosshair is on is what the key
    // takes (a can on the counter beside a machine is as near the chest as its button). The
    // camera is still settling behind the body: aimed again each step.
    for (int i = 0; i < 20; ++i) {
        const glm::vec3 d = kFlat + at - sim.Camera().Position();
        sim.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
        sim.Step(PlayerControls{}, kDt);
    }
}
int PropNamed(Simulation& sim, const char* name, int skip = 0) {
    for (size_t i = 0; i < sim.Props().size(); ++i) {
        if (sim.Props()[i].def.name == name && !sim.Props()[i].inBag && skip-- == 0) return static_cast<int>(i);
    }
    return -1;
}
// The nearest a part of the fixture comes to the line through the player's body (0: touching it).
float DoorToBody(Simulation& sim, int fixture) {
    float best = 1e9f;
    const LevelFixture& def = sim.GetLevel().fixtures[static_cast<size_t>(fixture)];
    for (size_t p = 0; p < def.parts.size(); ++p) {
        if (!def.parts[p].collide) continue;
        const Xform at = sim.FixturePartPose(fixture, static_cast<int>(p));
        for (float y : {0.25f, 0.9f, 1.5f}) {
            const glm::vec3 l = glm::conjugate(at.rot) * (sim.Player().Position() + kUp * y - at.pos);
            best = std::min(best, glm::length(l - glm::clamp(l, -def.parts[p].half, def.parts[p].half)));
        }
    }
    return best;
}

const glm::vec3 kFridgeSpot{1.25f, 0.0f, 0.85f}, kFridgeHandle{0.65f, 1.20f, 0.60f};
const glm::vec3 kCoffeeSpot{1.15f, 0.0f, 3.86f}, kCoffeeButton{0.46f, 1.23f, 3.86f};
const glm::vec3 kBagSpot{0.95f, 0.0f, 5.25f}, kBag{0.20f, 0.69f, 5.25f};

void Items(Simulation& sim, Report& r) {
    // --- The fridge ------------------------------------------------------------------------
    sim.Reset();
    const int fridge = sim.FindFixture("fridge"), machine = sim.FindFixture("coffee_machine");
    r.prefix = "fridge";
    r.True("the flat has a fridge and a coffee machine", fridge >= 0 && machine >= 0);
    if (fridge < 0 || machine < 0) return;
    Stand(sim, kFridgeSpot, kFridgeHandle);
    r.True("in reach, facing it: the interact key would open it", sim.FixtureCandidate() == fridge && sim.InteractPrompt() == "Open fridge");
    {
        // Behind the closed door the gold bar is out of sight: not something to pick up.
        const int bar = sim.Player().PickupCandidate();
        r.True("nothing behind the closed door is offered to the hand", bar < 0 || sim.Props()[static_cast<size_t>(bar)].def.name != "gold_bar");
    }
    Use(sim);
    float palm = 1e9f, tOpened = -1.0f, tFull = -1.0f, clear = 1e9f, openAtTouch = -1.0f;
    for (float t = 0.0f; t < 3.5f; t += kDt) {
        sim.Step(PlayerControls{}, kDt);
        if (tOpened < 0.0f) {
            for (Side s : {kLeft, kRight}) palm = std::min(palm, glm::distance(sim.Player().PalmWorld(s), sim.FixtureHandle(fridge)));
            if (sim.Happened("opened", "fridge") > 0) tOpened = t, openAtTouch = sim.Fixtures()[static_cast<size_t>(fridge)].open;
        }
        clear = std::min(clear, DoorToBody(sim, fridge));
        if (tFull < 0.0f && sim.Fixtures()[static_cast<size_t>(fridge)].open >= 1.0f) tFull = t;
    }
    r.True("the key pressed: the door is opened", tOpened >= 0.0f);
    r.Max("... once the hand is at the handle (nearest palm before it moved)", palm, 0.08f, "m");
    r.Max("... not before (door open when the hand arrived)", openAtTouch, 0.05f);
    r.Min("... after a reach, not at once (s to the touch)", tOpened, 0.2f, "s");
    r.True("the door swings fully open", tFull >= 0.0f);
    if (tFull >= 0.0f) r.Max("... in (s from the key)", tFull, 2.2f, "s");
    r.Min("the door never comes into the body (nearest it got)", clear, 0.28f, "m");
    r.True("the body stayed on its feet", sim.Player().State() == BodyState::Locomotion);
    r.True("open: the interact key would close it", sim.InteractPrompt().rfind("Close fridge", 0) == 0 || sim.InteractPrompt().rfind("Take", 0) == 0 || sim.InteractPrompt().rfind("Pick up", 0) == 0);

    r.prefix = "fridge, someone in the way";
    sim.Reset();
    Stand(sim, {1.12f, 0.0f, 0.42f}, kFridgeHandle);  // right in the door's swing
    sim.UseFixture(fridge);
    float most = 0.0f, gap = 1e9f;
    Run(sim, 2.0f, nullptr, nullptr, [&](float) {
        most = std::max(most, sim.Fixtures()[static_cast<size_t>(fridge)].open);
        gap  = std::min(gap, DoorToBody(sim, fridge));
    });
    r.Max("the door stops short of the body (how far it opened)", most, 0.9f);
    r.Min("... without touching it (nearest it got)", gap, 0.28f, "m");
    sim.TeleportPlayer(kFlat + glm::vec3(2.9f, 0.0f, 1.0f), 0.0f);
    Run(sim, 1.5f, nullptr);
    r.Near("the way clear, it finishes opening", sim.Fixtures()[static_cast<size_t>(fridge)].open, 1.0f, 0.001f);
    sim.UseFixture(fridge);
    Run(sim, 1.5f, nullptr);
    r.Near("worked again, it closes", sim.Fixtures()[static_cast<size_t>(fridge)].open, 0.0f, 0.001f);
    r.Near("... and the journal has it opened once, closed once", static_cast<float>(sim.Happened("opened", "fridge") * 10 + sim.Happened("closed", "fridge")), 11.0f, 0.0f);

    // --- The coffee machine and the mug ------------------------------------------------------
    r.prefix = "coffee";
    sim.Reset();
    Stand(sim, kCoffeeSpot, kCoffeeButton);
    r.True("in reach: the interact key would use the machine", sim.FixtureCandidate() == machine && sim.InteractPrompt() == "Use coffee machine");
    Use(sim);
    Run(sim, 1.6f, nullptr);
    r.Near("the key pressed: it starts (after the hand touched it)", static_cast<float>(sim.Happened("started", "coffee_machine")), 1.0f, 0.0f);
    r.True("at work, it says so", sim.InteractPrompt() == "coffee machine at work...");
    Use(sim);
    Run(sim, 1.2f, nullptr);
    r.Near("pressed again while at work: nothing more", static_cast<float>(sim.Happened("started", "coffee_machine")), 1.0f, 0.0f);
    r.True("no mug before it is done", PropNamed(sim, "mug") < 0);
    Run(sim, 2.6f, nullptr);
    const int mug = PropNamed(sim, "mug");
    r.True("done: a mug stands on its tray", mug >= 0 && sim.Happened("made", "mug") == 1);
    if (mug < 0) return;
    {
        const glm::vec3 at = sim.Physics().GetPose(sim.Props()[static_cast<size_t>(mug)].body).pos - kFlat;
        r.Near("... on the tray, not fallen (height)", at.y, 0.935f + 0.048f, 0.03f, "m");
        r.Max("... where the machine put it (off the spot)", glm::length(Flatten(at - glm::vec3(0.53f, 0.0f, 3.875f))), 0.04f, "m");
    }
    r.True("the interact key would pick the mug up", sim.InteractPrompt() == "Pick up mug");
    Use(sim);
    Run(sim, 2.0f, nullptr);
    r.True("picked up: the mug is in a hand", sim.Player().DrinkInHand() == mug && sim.Happened("took", "mug") == 1);
    r.True("still at the machine: the interact key is the machine's", sim.InteractPrompt() == "Use coffee machine");
    sim.TeleportPlayer(kFlat + glm::vec3(3.2f, 0.0f, 4.6f), 0.0f);  // away from the machine
    Run(sim, 0.5f, nullptr);
    r.True("away from it, the mug in the hand: the interact key would drink", sim.InteractPrompt() == "Drink (3 left)");
    float mouth = 1e9f;
    bool  upright = true;
    Use(sim);
    Run(sim, 2.2f, nullptr, nullptr, [&](float) {
        for (Side s : {kLeft, kRight}) {
            if (sim.Player().ItemInHand(s) == mug) mouth = std::min(mouth, glm::distance(sim.Player().PalmWorld(s), sim.Player().HeadWorld()));
        }
        upright = upright && sim.Player().State() == BodyState::Locomotion;
    });
    r.Near("a sip: one less in the mug", static_cast<float>(sim.Props()[static_cast<size_t>(mug)].sips), 2.0f, 0.0f);
    r.Max("... the hand with the mug came to the mouth (nearest to the head)", mouth, 0.24f, "m");
    r.True("... standing as it was", upright);
    for (int i = 0; i < 2; ++i) {
        Use(sim);
        Run(sim, 2.2f, nullptr);
    }
    r.Near("three sips: empty", static_cast<float>(sim.Props()[static_cast<size_t>(mug)].sips), 0.0f, 0.0f);
    r.Near("... three in the journal", static_cast<float>(sim.Happened("drank", "mug")), 3.0f, 0.0f);
    r.True("an empty mug is not drunk from", sim.InteractPrompt().empty());
    DropKey(sim);
    Run(sim, 1.0f, nullptr);
    r.True("the drop key lets go of it", sim.Player().DrinkInHand() < 0);

    // --- The bag and the loot ----------------------------------------------------------------
    r.prefix = "bag";
    sim.Reset();
    Stand(sim, kBagSpot, kBag);
    r.True("by the bag: the interact key would put it on", sim.InteractPrompt() == "Put the bag on");
    Use(sim);
    Run(sim, 2.2f, nullptr);
    const int bag = sim.Player().WornBag();
    r.True("put on: it is worn, the hands are free", bag >= 0 && sim.Player().ItemInHand(kLeft) < 0 && sim.Player().ItemInHand(kRight) < 0 && sim.Happened("wore", "loot_bag") == 1);
    if (bag < 0) return;
    float offBack = 0.0f;
    Run(sim, 2.5f, [](float) { return Move(0.0f, 1.0f); }, nullptr, [&](float t) {
        if (t > 0.5f) offBack = std::max(offBack, glm::distance(sim.Physics().GetPose(sim.Props()[static_cast<size_t>(bag)].body).pos, sim.Player().ChestWorld()));
    });
    r.Max("walking: the bag stays on the back (furthest from the chest)", offBack, 0.32f, "m");
    struct Piece {
        const char* name;
        glm::vec3   spot, at;
        int         worth;
    };
    const Piece pieces[3] = {{"watch", {1.25f, 0.0f, 3.45f}, {2.25f, 0.93f, 3.45f}, 2500},
                             {"cash", {5.05f, 0.0f, 4.97f}, {5.75f, 0.43f, 4.97f}, 1000},
                             {"gold_bar", {6.55f, 0.0f, 1.12f}, {7.16f, 0.86f, 1.12f}, 5000}};
    int worth = 0;
    for (int i = 0; i < 3; ++i) {
        const Piece& p = pieces[i];
        r.prefix       = std::string("loot ") + p.name;
        Stand(sim, p.spot, p.at);
        r.True("the interact key would take it into the bag", sim.InteractPrompt() == std::string("Take ") + p.name + " (into the bag)");
        Use(sim);
        Run(sim, 2.2f, nullptr);
        worth += p.worth;
        r.Near("taken: pieces in the bag", static_cast<float>(sim.Props()[static_cast<size_t>(bag)].stowed), static_cast<float>(i + 1), 0.0f);
        r.Near("... what they are worth", static_cast<float>(sim.Props()[static_cast<size_t>(bag)].stowedValue), static_cast<float>(worth), 0.0f);
        r.True("... the hands are free again", sim.Player().ItemInHand(kLeft) < 0 && sim.Player().ItemInHand(kRight) < 0);
    }
    r.prefix = "bag";
    r.Near("three pieces looted in the journal", static_cast<float>(sim.Happened("looted")), 3.0f, 0.0f);
    sim.TeleportPlayer(kFlat + glm::vec3(3.0f, 0.0f, 4.6f), 0.0f);
    Run(sim, 0.5f, nullptr);
    DropKey(sim);
    Run(sim, 2.0f, nullptr);
    r.True("the drop key, hands empty: the bag comes off", sim.Player().WornBag() < 0 && sim.Happened("dropped_bag") == 1);
    r.Max("... and lies on the floor (its height)", sim.Physics().GetPose(sim.Props()[static_cast<size_t>(bag)].body).pos.y - kFlat.y, 0.35f, "m");
    r.Near("... with what was in it", static_cast<float>(sim.Props()[static_cast<size_t>(bag)].stowed), 3.0f, 0.0f);

    // --- The mission: the same things, in order ------------------------------------------------
    r.prefix = "mission";
    sim.Reset();
    const Mission& mission = sim.CurrentMission();
    r.Near("a morning at the flat: seven steps, none done", static_cast<float>(mission.steps.size() * 10 + static_cast<size_t>(mission.at)), 70.0f, 0.0f);
    // Out of order first: the bag put on before anything else does not pass the steps before it.
    Stand(sim, kBagSpot, kBag);
    Use(sim);
    Run(sim, 2.2f, nullptr);
    r.Near("the bag put on first: still at the first step", static_cast<float>(mission.at), 0.0f, 0.0f);
    Stand(sim, kFridgeSpot, kFridgeHandle);
    Use(sim);
    Run(sim, 2.5f, nullptr);
    r.Near("the fridge opened: on to the coffee", static_cast<float>(mission.at), 1.0f, 0.0f);
    Stand(sim, kCoffeeSpot, kCoffeeButton);
    Use(sim);
    Run(sim, 1.6f, nullptr);
    r.Near("the machine started: wait for the mug", static_cast<float>(mission.at), 2.0f, 0.0f);
    Run(sim, 3.6f, nullptr);
    Use(sim);
    Run(sim, 2.0f, nullptr);
    r.Near("the mug taken: drink", static_cast<float>(mission.at), 3.0f, 0.0f);
    sim.TeleportPlayer(kFlat + glm::vec3(3.2f, 0.0f, 4.6f), 0.0f);
    Run(sim, 0.5f, nullptr);
    Use(sim);
    Run(sim, 2.2f, nullptr);
    r.Near("a sip, and the bag already on: on to the valuables", static_cast<float>(mission.at), 5.0f, 0.0f);
    DropKey(sim);  // the mug, to free the hand
    Run(sim, 0.8f, nullptr);
    for (const Piece& p : pieces) {
        Stand(sim, p.spot, p.at);
        Use(sim);
        Run(sim, 2.2f, nullptr);
    }
    r.Near("three valuables in the bag: leave", static_cast<float>(mission.at), 6.0f, 0.0f);
    sim.TeleportPlayerTo("apartment_hall");
    Run(sim, 0.5f, nullptr);
    for (float t = 0.0f; t < 6.0f && sim.LastPortal() != "apartment_exit"; t += kDt) sim.Step(Move(1.0f), kDt);
    Run(sim, 0.5f, nullptr);
    r.True("out by the pad at the front door: the mission is done", mission.Complete());
    r.True("... with the bag still on, back at the test level", sim.Player().WornBag() >= 0 && !sim.GetLevel().ZoneAt(sim.Player().Position()));
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> ItemScenarios() {
    return {
        {"items", Items},
    };
}

// Things to work with the interact key (sim/Interactables.cpp), in the apartment: the fridge's
// door, the coffee machine and its mug, the bag and the loot; and the mission made of them.
// Each is measured as a person would do it: the hand reaches the handle before the door moves,
// the door does not pass through the body, the mug stands where the machine put it, the hand
// with the mug comes to the mouth, the bag rides on the back, loot leaves the hand for the bag.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <filesystem>
#include <cstdio>
#include <string>

#include "TestKit.h"
#include "app/BagFitEditor.h"
#include "world/Level.h"
#include "world/BagWear.h"
#include "world/WeaponBake.h"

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

// How a worn bag sits: its body (the prop's box at the lattice's best fit) against the skin of the
// trunk.
struct BagFit {
    float deepest = 0.0f;  // trunk skin inside the box: deepest (m)
    float gap     = 9.0f;  // the box's wearer side to the nearest trunk skin before it (m)
};

BagFit FitOf(const Character& p, const Prop& bag, const Xform& pose) {
    BagFit          out;
    const Skeleton& sk = p.Skel();
    const auto&     m  = sk.Map();
    std::vector<int> trunk = {m.hips, m.chest, m.clavicle[0], m.clavicle[1]};
    trunk.insert(trunk.end(), m.spineChain.begin(), m.spineChain.end());
    const Xform     w  = p.World();
    const Xform     to = pose.Inverse();
    const glm::vec3 h  = bag.def.shape.half;
    for (const SkinVertex& v : sk.BodySkin()) {
        int k = 0;
        for (int i = 1; i < 4; ++i) if (v.weight[i] > v.weight[k]) k = i;
        if (std::find(trunk.begin(), trunk.end(), v.bone[k]) == trunk.end()) continue;
        const glm::vec3 q = to.Apply(w.pos + w.rot * sk.Skinned(v, p.Globals()));
        if (std::abs(q.x) > h.x || std::abs(q.y) > h.y || q.z < -h.z) continue;
        if (q.z < h.z) out.deepest = std::max(out.deepest, h.z - q.z);
        else out.gap = std::min(out.gap, q.z - h.z);
    }
    return out;
}

// The strap's nearest to a point (m).
float StrapTo(const std::vector<glm::vec3>& line, const glm::vec3& at) {
    float best = 9.0f;
    for (size_t i = 0; i + 1 < line.size(); ++i) {
        const glm::vec3 a = line[i], ab = line[i + 1] - a;
        const float     l2 = glm::dot(ab, ab);
        const float     u  = l2 > 1e-12f ? std::clamp(glm::dot(at - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
        best               = std::min(best, glm::distance(at, a + ab * u));
    }
    return best;
}

// The worn strap's line against the wearer's trunk capsules: deepest in (m).
float StrapInto(const Character& c, const std::vector<glm::vec3>& line) {
    float deepest = 0.0f;
    for (const BoneCapsule& cap : c.BagLayout().body) {
        const Xform     b  = c.World() * c.Globals()[static_cast<size_t>(cap.bone)];
        const glm::vec3 a  = b.Apply(cap.a), ab = b.Apply(cap.b) - a;
        const float     l2 = glm::dot(ab, ab);
        for (const glm::vec3& q : line) {
            const float u = l2 > 1e-12f ? std::clamp(glm::dot(q - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
            deepest       = std::max(deepest, cap.radius - glm::distance(q, a + ab * u));
        }
    }
    return deepest;
}

// The furthest of the worn strap's fixed points off its drawn line (m): it runs through them all.
float StrapOffPoints(const Character& c, const BagWear& wear, const std::vector<glm::vec3>& line) {
    float worst = 0.0f;
    for (const WearPoint& q : wear.strap) worst = std::max(worst, StrapTo(line, c.WearFrame(q.bone).Apply(q.pos)));
    return worst;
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
    {
        // Standing with it on: the soft bag at its place on the back (its wear layout: by hand in the
        // Bag fit editor, or laid out by the wearer), its strap fixed on the body.
        Prop&            b     = sim.Props()[static_cast<size_t>(bag)];
        const Character& pl    = sim.Player();
        BagWears::Entry& entry = BagWears::Get(b.def.model);
        Run(sim, 1.5f, nullptr);
        r.True("the duffel has its model (baked) and is soft", PropBakes::Get(b.def.model).status == WeaponBake::Fresh && b.soft && b.soft->Ready());
        r.True(entry.fromFile ? "its wear layout is in use (its file)" : "its wear layout is in use (laid out by the wearer)", entry.has);
        auto place = [&] { return pl.WearFrame(entry.wear.bone) * Xform{entry.wear.pos, entry.wear.Turn()}; };
        const Xform pose = sim.Physics().GetPose(b.body);
        r.Max("worn, standing: at its place (off where its layout puts it)", glm::distance(pose.pos, place().pos), 0.01f, "m");
        r.Max("... turned as it has it (off)", glm::degrees(2.0f * std::acos(std::min(std::abs(glm::dot(pose.rot, place().rot)), 1.0f))), 3.0f, "deg");
        const BagFit f = FitOf(pl, b, pose);
        r.Max("worn, standing: the back inside the duffel (deepest)", f.deepest, 0.03f, "m");
        r.Max("worn, standing: the duffel off the back (gap)", f.gap, 0.06f, "m");
        const glm::vec3 across = b.soft->Turn() * glm::vec3(1.0f, 0.0f, 0.0f), up = b.soft->Turn() * kUp;
        const glm::vec3 left   = pl.World().rot * glm::vec3(1.0f, 0.0f, 0.0f);
        r.Max("worn, standing: lying across the back (its long side off the body's side to side)", glm::degrees(std::acos(std::clamp(glm::dot(across, left), -1.0f, 1.0f))), 12.0f, "deg");
        // (Off the middle of the back by more than a hand: slid to one side, it wrapped round the flank.)
        r.Max("worn, standing: on the middle of the back (side to side)", std::abs((pl.World().Inverse() * pose).pos.x), 0.06f, "m");
        r.Max("worn, standing: upright (off the vertical)", glm::degrees(std::acos(std::clamp(glm::dot(up, kUp), -1.0f, 1.0f))), 12.0f, "deg");
        // The strap: not simulated while worn, fixed where its layout has it and taut to the bag.
        const std::vector<glm::vec3>& line = b.soft->StrapLine();
        r.True("worn, standing: the strap is the worn line (not the rope)", b.soft->Worn() && line.size() >= entry.wear.strap.size() + 2);
        r.Max("worn, standing: the strap through its fixed points (furthest off)", StrapOffPoints(pl, entry.wear, line), 0.001f, "m");
        r.Max("worn, standing: its ends on the bag (furthest off)", std::max(glm::distance(line.front(), b.soft->Deformed(entry.wear.ends[0])), glm::distance(line.back(), b.soft->Deformed(entry.wear.ends[1]))), 0.001f, "m");
        r.Max("worn, standing: the strap into the body (deepest)", StrapInto(pl, line), 0.01f, "m");
        r.Max("worn, standing: the bag's points into the body (deepest)", b.soft->Deepest(), 0.03f, "m");
        // The Bag fit editor: a click on a marker picks it (the user's report: the strap's points
        // could not be picked). A view from the front left at the chest, 1600 x 900.
        {
            BagFitEditor    ed;
            const glm::vec3 chest = pl.ChestWorld();
            const glm::vec3 eye   = chest + pl.World().rot * glm::vec3(0.6f, 0.1f, 1.1f);
            const glm::mat4 vp    = glm::perspective(Radians(50.0f), 1600.0f / 900.0f, 0.05f, 100.0f) * glm::lookAt(eye, chest, kUp);
            const glm::vec2 display(1600.0f, 900.0f);
            auto            screen = [&](const glm::vec3& p) {
                const glm::vec4 c = vp * glm::vec4(p, 1.0f);
                return glm::vec2((c.x / c.w * 0.5f + 0.5f) * display.x, (0.5f - c.y / c.w * 0.5f) * display.y);
            };
            const auto marks = ed.MarkersNow(sim);
            r.True("bag fit editor: markers for the bag, both ends and every strap point", marks.size() == entry.wear.strap.size() + 3);
            int tried = 0, missed = 0;
            for (size_t i = 0; i < marks.size(); ++i) {
                const glm::vec2 s = screen(marks[i].at);
                float           closest = 1e9f;  // (a marker with another under 6 px is left out)
                for (size_t j = 0; j < marks.size(); ++j) {
                    if (j != i) closest = std::min(closest, glm::distance(s, screen(marks[j].at)));
                }
                if (closest < 6.0f) continue;
                ++tried;
                const bool hit = ed.PickAt(sim, vp, display, s + glm::vec2(2.0f, -1.0f));
                if (!hit || ed.Picked() != marks[i].pick || ed.PickedIndex() != marks[i].index) ++missed;
            }
            r.Min("bag fit editor: markers clicked", static_cast<float>(tried), static_cast<float>(marks.size() - 2), "");
            r.Max("bag fit editor: clicks on a marker that picked another or none", static_cast<float>(missed), 0.0f, "");
            // Off every marker: nothing picked, the pick kept.
            const BagFitEditor::Pick was = ed.Picked();
            const int                wasAt = ed.PickedIndex();
            const bool               off   = ed.PickAt(sim, vp, display, {5.0f, 5.0f});
            r.True("bag fit editor: a click off every marker picks nothing and keeps the pick", !off && ed.Picked() == was && ed.PickedIndex() == wasAt);
            // The eye turned away: the markers are behind it and none is picked.
            const glm::mat4 away = glm::perspective(Radians(50.0f), 1600.0f / 900.0f, 0.05f, 100.0f) * glm::lookAt(eye, eye + (eye - chest), kUp);
            r.True("bag fit editor: markers behind the eye are not picked", !ed.PickAt(sim, away, display, {800.0f, 450.0f}, 2000.0f));
            // The window away from the desktop's corner (ImGui viewports: the user's markers and
            // gizmo were drawn off by its place): drawn and picked at the projection plus it.
            {
                const glm::vec2 origin(1920.0f, 200.0f);
                int             picked = 0, off = 0;
                for (const BagFitEditor::Marker& m : ed.MarkersNow(sim)) {
                    glm::vec2 at, plain;
                    if (!BagFitEditor::ToScreen(vp, display, origin, m.at, at) || !BagFitEditor::ToScreen(vp, display, glm::vec2(0.0f), m.at, plain)) continue;
                    if (glm::distance(at, plain + origin) > 0.01f) ++off;
                    if (ed.PickAt(sim, vp, display, at + glm::vec2(2.0f, -1.0f), 6.0f, origin) && ed.Picked() == m.pick &&
                        (m.pick != BagFitEditor::Pick::Point || ed.PickedIndex() == m.index))
                        ++picked;
                }
                r.Max("bag fit editor, window off the corner: markers not at the projection plus its place", static_cast<float>(off), 0.0f);
                r.Min("bag fit editor, window off the corner: markers clicked", static_cast<float>(picked), 9.0f);
            }

            // The user's asks: the fit kept in its file (with the strap's twists), the body stopped
            // while fitting, the strap turned about its run where asked.
            BagWears::Entry& entry = BagWears::Get(b.def.model);
            const BagWear    kept  = entry.wear;
            BagWear          w     = kept;
            if (!w.strap.empty()) w.strap[w.strap.size() / 2].twist = 30.0f;
            w.endTwist[1] = -45.0f;
            const std::string path = (std::filesystem::temp_directory_path() / "loco_bag_wear_check.json").string();
            BagWear           back;
            std::string       err;
            const bool        io = BagWears::Write(path, w, &err) && BagWears::Read(path, back, &err);
            std::filesystem::remove(path);
            r.True("bag fit: the twists are saved and read back",
                   io && back.endTwist[1] == -45.0f && back.strap.size() == w.strap.size() && (w.strap.empty() || back.strap[w.strap.size() / 2].twist == 30.0f));
            r.True("bag fit editor: closed, the body is not stopped", !ed.PausesBody());
            ed.Toggle(sim, eye, chest - eye);
            r.True("bag fit editor: opened, the body is stopped", ed.PausesBody());
            ed.TogglePause();
            r.True("bag fit editor: P lets the body go", !ed.PausesBody());
            ed.TogglePause();
            // Stopped: the bag still follows a change of its place, and the strap's twist is drawn.
            entry.wear = w;
            entry.wear.pos += glm::vec3(0.0f, 0.05f, 0.0f);
            ++entry.version;
            for (int i = 0; i < 30; ++i) sim.Player().RefreshWornBag();
            const Xform     place = pl.WearFrame(entry.wear.bone) * Xform{entry.wear.pos, entry.wear.Turn()};
            r.Max("bag fit editor, body stopped: the bag off its new place", glm::distance(b.soft->Pose().pos, place.pos), 0.01f, "m");
            const std::vector<float>& twist = b.soft->StrapTwist();
            bool                      has45 = false;
            for (const float a : twist) has45 = has45 || std::abs(a + 45.0f) < 1e-3f;
            r.True("bag fit: the strap's twist goes with every point of its line", twist.size() == b.soft->StrapLine().size() && has45);
            ed.Toggle(sim, eye, chest - eye);
            r.True("bag fit editor: closed again, nothing saved unasked", !ed.Open());
            entry.wear = kept;
            ++entry.version;
            sim.Player().RefreshWornBag();
        }
        // Run: it lags, swings and comes back, out of shape a little and never wild; the strap stays
        // on its points whatever the body does.
        float       swing = 0.0f, outOfShape = 0.0f, strapIn = 0.0f, strapOff = 0.0f;
        const Xform rel0 = pl.WearFrame(entry.wear.bone).Inverse() * pose;
        auto        offPlace = [&] { return glm::distance((pl.WearFrame(entry.wear.bone).Inverse() * sim.Physics().GetPose(b.body)).pos, rel0.pos); };
        Run(sim, 3.0f, [](float t) {
            PlayerControls c = Move(0.0f, 1.0f);
            c.sprint         = t > 1.2f;
            return c;
        }, nullptr, [&](float t) {
            if (t < 0.4f) return;
            swing      = std::max(swing, offPlace());
            outOfShape = std::max(outOfShape, b.soft->OutOfShape());
            strapIn    = std::max(strapIn, StrapInto(pl, b.soft->StrapLine()));
            strapOff   = std::max(strapOff, StrapOffPoints(pl, entry.wear, b.soft->StrapLine()));
        });
        r.Min("running: the bag swings on the back (furthest off its place, the bone's frame)", swing, 0.01f, "m");
        r.Max("running: ... within reason", swing, 0.20f, "m");
        r.Max("running: the bag out of its shape (most)", outOfShape, 0.10f, "m");
        r.Max("running: the strap into the body (deepest)", strapIn, 0.02f, "m");
        r.Max("running: the strap through its fixed points (furthest off)", strapOff, 0.001f, "m");
        r.Near("running: states laid back", static_cast<float>(b.soft->Resets()), 0.0f, 0.0f);
        Run(sim, 1.5f, nullptr);
        r.Max("stopped: back at its place (off it, 1.5 s after)", offPlace(), 0.015f, "m");
        // Edited live (the Bag fit editor): moved up 5 cm, it is there a moment later, and back.
        const BagWear kept = entry.wear;
        entry.wear.pos.y += 0.05f;
        ++entry.version;
        Run(sim, 1.0f, nullptr);
        r.Max("edited live: moved up 5 cm, it follows (off its new place)", glm::distance(sim.Physics().GetPose(b.body).pos, place().pos), 0.01f, "m");
        entry.wear = kept;
        ++entry.version;
        // "No swing" (the editor's, to fit it standing): held right at its place while running.
        entry.still = true;
        float stillOff = 0.0f;
        Run(sim, 1.5f, [](float) { return Move(0.0f, 1.0f); }, nullptr, [&](float t) {
            if (t > 0.2f) stillOff = std::max(stillOff, glm::distance(sim.Physics().GetPose(b.body).pos, place().pos));
        });
        entry.still = false;
        r.Max("no swing: held at its place while running (off it)", stillOff, 0.005f, "m");
        Run(sim, 1.0f, nullptr);
        // A layout file that does not read: refused, and the one in use kept.
        {
            const std::string broken = (std::filesystem::temp_directory_path() / "loco_bad.wear.json").string();
            std::ofstream(broken) << "{ \"pos\": [0, 1, ";
            BagWear     w;
            std::string error;
            r.True("a broken layout file is refused, with why", !BagWears::Read(broken, w, &error) && !error.empty());
            std::filesystem::remove(broken);
        }
        // Saved and read back: the same layout.
        {
            const std::string path = (std::filesystem::temp_directory_path() / "loco_test.wear.json").string();
            BagWear           back;
            const bool        ok = BagWears::Write(path, entry.wear, nullptr) && BagWears::Read(path, back, nullptr);
            r.True("a layout written and read back is the same", ok && glm::distance(back.pos, entry.wear.pos) < 1e-3f && glm::distance(back.turn, entry.wear.turn) < 1e-2f &&
                                                                  back.strap.size() == entry.wear.strap.size() && back.bone == entry.wear.bone &&
                                                                  (back.strap.empty() || glm::distance(back.strap.back().pos, entry.wear.strap.back().pos) < 1e-3f));
            std::filesystem::remove(path);
        }
        // Turned by hand (the gizmo): the angles it stores give the same turn back.
        {
            BagWear     w;
            const glm::quat q = glm::normalize(glm::angleAxis(0.4f, glm::normalize(glm::vec3(0.3f, 1.0f, -0.2f))));
            w.SetTurn(q);
            r.Max("a turn set by hand reads back the same (off)", glm::degrees(2.0f * std::acos(std::min(std::abs(glm::dot(w.Turn(), q)), 1.0f))), 0.05f, "deg");
        }
    }
    float offBack = 0.0f;
    Run(sim, 2.5f, [](float) { return Move(0.0f, 1.0f); }, nullptr, [&](float t) {
        if (t > 0.5f) offBack = std::max(offBack, glm::distance(sim.Physics().GetPose(sim.Props()[static_cast<size_t>(bag)].body).pos, sim.Player().ChestWorld()));
    });
    // (It hangs low on the back, its middle some 0.33 m from the chest bone standing.)
    r.Max("walking: the bag stays on the back (furthest from the chest)", offBack, 0.42f, "m");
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
    const glm::vec3 droppedAt = sim.Player().Position();
    DropKey(sim);
    Run(sim, 2.0f, nullptr);
    r.True("the drop key, hands empty: the bag comes off", sim.Player().WornBag() < 0 && sim.Happened("dropped_bag") == 1);
    // It falls against the legs: it must not push the one who dropped it (it ignores that body until
    // it is clear of it).
    {
        glm::vec3 moved = sim.Player().Position() - droppedAt;
        moved.y         = 0.0f;
        r.Max("... the one who dropped it not pushed by it (moved)", glm::length(moved), 0.05f, "m");
        r.True("... standing (not knocked down, not staggering)", sim.Player().State() != BodyState::Ragdoll);
    }
    r.Max("... and lies on the floor (its height)", sim.Physics().GetPose(sim.Props()[static_cast<size_t>(bag)].body).pos.y - kFlat.y, 0.35f, "m");
    r.Near("... with what was in it", static_cast<float>(sim.Props()[static_cast<size_t>(bag)].stowed), 3.0f, 0.0f);
    {
        const Prop& b   = sim.Props()[static_cast<size_t>(bag)];
        const Xform pose = sim.Physics().GetPose(b.body);
        float       low = 1e9f, high = -1e9f;
        r.True("... the strap is a rope again (fell from the line it had worn)", !b.soft->Worn());
        {
            BagFitEditor ed;
            r.True("bag fit editor: with the bag off, no markers and nothing picked", ed.MarkersNow(sim).empty() && !ed.PickAt(sim, glm::mat4(1.0f), {1600.0f, 900.0f}, {800.0f, 450.0f}, 2000.0f));
        }
        for (const glm::vec3& q : b.soft->Strap().Points()) low = std::min(low, q.y), high = std::max(high, q.y);
        r.Min("... its strap lies on the floor or on it (lowest)", low - kFlat.y, -0.01f, "m");
        r.Max("... and does not stand up off it (highest over its middle)", high - pose.pos.y, b.def.shape.half.y + 0.12f, "m");
    }
    // The one who dropped it walks off: clear of the body, it is an ordinary thing again (others,
    // and they, bump into it).
    sim.TeleportPlayer(kFlat + glm::vec3(3.0f, 0.0f, 3.0f), 0.0f);
    Run(sim, 0.4f, nullptr);
    r.True("... the one who dropped it gone: it collides with bodies again", sim.Props()[static_cast<size_t>(bag)].asideOf < 0);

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

// Jumping with the bag on (the user: "quando eu to pulando a bolsa ta ficando maluca"): the
// take-off, the flight and the landing throw the trunk about in a tick; the bag, strapped to it,
// goes with it, swings a little after and comes back. Standing, running, onto a ledge and down a
// drop. Measured each tick in the trunk's frame (the frame the bag is worn in): how far the bag is
// off its place, how hard it is thrown about against that frame, how far out of shape it goes.
void BagJump(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        const char* marker;  // empty: where the bag was put on
        float       time;
        PlayerControls (*drive)(float t);
    };
    const Case cases[] = {
        {"standing jump", "", 2.5f, [](float t) {
             PlayerControls c;
             c.jump = t >= 0.3f - kDt * 0.5f && t < 0.3f + kDt * 0.5f;
             return c;
         }},
        {"running jump", "track", 3.5f, [](float t) {
             PlayerControls c = Move(1.0f);
             c.sprint         = true;
             c.jump           = t >= 1.4f - kDt * 0.5f && t < 1.4f + kDt * 0.5f;
             if (t > 2.4f) c = PlayerControls{};
             return c;
         }},
        {"onto a ledge", "trav_mantle1_near", 4.0f, [](float t) {
             PlayerControls c;
             c.jump = t >= 0.25f - kDt * 0.5f && t < 0.25f + kDt * 0.5f;
             return c;
         }},
        {"down a drop", "drop1", 4.0f, [](float t) { return t < 1.6f ? Move(1.0f) : PlayerControls{}; }},
    };
    for (const Case& k : cases) {
        r.prefix = std::string("bag jump, ") + k.name;
        sim.Reset();
        Stand(sim, kBagSpot, kBag);
        Use(sim);
        Run(sim, 2.2f, nullptr);
        Character& pl  = sim.Player();
        const int  bag = pl.WornBag();
        r.True("the bag is on", bag >= 0);
        if (bag < 0) continue;
        if (*k.marker) sim.TeleportPlayerTo(k.marker);
        Run(sim, 1.0f, nullptr);
        const Prop&            b     = sim.Props()[static_cast<size_t>(bag)];
        const BagWears::Entry& entry = BagWears::Get(b.def.model);
        const float            startY = pl.Position().y;
        float      off = 0.0f, thrown = 0.0f, frameThrown = 0.0f, outOfShape = 0.0f, strapOff = 0.0f, lowest = 1e9f, highest = -1e9f;
        float      thrownAt = 0.0f, offAt = 0.0f, pushedThen = 0.0f, pushedMost = 0.0f;
        glm::vec3  wasRel(0.0f), wasVel(0.0f), wasFramePos(0.0f), wasFrameVel(0.0f);
        int        ticks = 0;
        bool       left  = false;
        Run(sim, k.time, k.drive, nullptr, [&](float t) {
            // (The lattice's fit, what is drawn: the physics body follows it a tick late.)
            const Xform     frame = pl.WearFrame(entry.wear.bone);
            const glm::vec3 rel   = frame.Inverse().Apply(b.soft ? b.soft->Pose().pos : sim.Physics().GetPose(b.body).pos);
            if (glm::distance(rel, entry.wear.pos) > off) off = glm::distance(rel, entry.wear.pos), offAt = t;
            const glm::vec3 vel   = (rel - wasRel) / kDt;
            const glm::vec3 fvel  = (frame.pos - wasFramePos) / kDt;
            if (ticks >= 2) {
                const float a = glm::length(vel - wasVel) / kDt;
                if (a > thrown) thrown = a, thrownAt = t, pushedThen = b.soft ? b.soft->Deepest() : 0.0f;
                pushedMost = std::max(pushedMost, b.soft ? b.soft->Deepest() : 0.0f);
                frameThrown = std::max(frameThrown, glm::length(fvel - wasFrameVel) / kDt);
            }
            wasRel = rel, wasVel = vel, wasFramePos = frame.pos, wasFrameVel = fvel;
            ++ticks;
            outOfShape = std::max(outOfShape, b.soft ? b.soft->OutOfShape() : 0.0f);
            if (b.soft) strapOff = std::max(strapOff, StrapOffPoints(pl, entry.wear, b.soft->StrapLine()));
            lowest  = std::min(lowest, pl.Position().y - startY);
            highest = std::max(highest, pl.Position().y - startY);
            left    = left || pl.State() == BodyState::Air || pl.Traversal().active;
        });
        r.True("the feet left the ground (a jump, a climb or a fall)", left || highest > 0.2f || lowest < -0.3f);
        r.Info("feet: highest over the start", highest, "m");
        r.Info("feet: lowest under the start", lowest, "m");
        r.Info("the trunk thrown about (its hardest change of speed)", frameThrown, "m/s2");
        r.Info("... the bag thrown about against the trunk: when", thrownAt, "s");
        r.Info("... pushed out of the body then (deepest)", pushedThen, "m");
        r.Info("pushed out of the body (deepest, any tick)", pushedMost, "m");
        // (The trunk's own jolts reach 400 m/s2 on landing: the bag is to feel a share of them, not
        // add its own.)
        r.Max("the bag thrown about against the trunk (hardest)", thrown, 120.0f, "m/s2");
        r.Max("... against the trunk's own (share)", thrown / std::max(frameThrown, 1.0f), 0.75f);
        r.Info("... the bag furthest off its place: when", offAt, "s");
        r.Max("the bag off its place on the back (furthest)", off, 0.08f, "m");
        r.Max("the bag out of shape (most)", outOfShape, 0.04f, "m");
        r.Max("the strap off its points on the body (furthest)", strapOff, 0.001f, "m");
        r.True("the bag still on at the end", pl.WornBag() == bag);
    }
    r.prefix.clear();
}

// Every bag of the bag pack on the night yard's workbench (world/Level.cpp, AddNightYard): each
// drawn from its own baked model, each put on from beside the bench and worn on the back.
void BagsAll(Simulation& sim, Report& r) {
    const glm::vec3                 yard{kNightYardX, 0.0f, kNightYardZ};
    const std::vector<std::string>& models = PropLibrary::BagModels();
    int                             found  = 0;
    for (const std::string& model : models) {
        for (const Prop& p : sim.Props()) found += (p.def.model == model && p.def.bag > 0 && glm::distance(Flatten(sim.Physics().GetPose(p.body).pos), Flatten(yard)) < 80.0f) ? 1 : 0;
    }
    r.Near("bags of the pack on the workbench", static_cast<float>(found), static_cast<float>(models.size()), 0.0f);
    r.True("twelve models in the pack", models.size() == 12);
    for (const std::string& model : models) {
        r.prefix = model;
        sim.Reset();
        int bag = -1;
        for (size_t i = 0; i < sim.Props().size(); ++i) {
            const Prop& p = sim.Props()[i];
            if (p.def.model == model && p.def.bag > 0 && glm::distance(Flatten(sim.Physics().GetPose(p.body).pos), Flatten(yard)) < 80.0f) bag = static_cast<int>(i);
        }
        r.True("on the workbench", bag >= 0);
        if (bag < 0) continue;
        const glm::vec3 at = sim.Physics().GetPose(sim.Props()[static_cast<size_t>(bag)].body).pos;
        r.True("drawn from its baked model (made by bake-props.ps1)", PropBakes::Get(model).status == WeaponBake::Fresh);
        // Beside the bench on the near side of its row, looking at the bag.
        const float     side = (at.z - yard.z) < 51.0f ? -1.0f : 1.0f;
        const glm::vec3 feet{at.x, 0.0f, at.z + side * 0.95f};
        sim.TeleportPlayer(feet, YawOf(Flatten(at - feet)));
        Run(sim, 0.5f, nullptr);
        for (int i = 0; i < 20; ++i) {
            const glm::vec3 d = at - sim.Camera().Position();
            sim.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
            sim.Step(PlayerControls{}, kDt);
        }
        r.True("by it: the interact key would put it on", sim.InteractPrompt() == "Put the bag on");
        Use(sim);
        Run(sim, 2.2f, nullptr);
        r.True("put on: this bag is worn", sim.Player().WornBag() == bag);
        Run(sim, 1.0f, nullptr);
        const Prop& worn = sim.Props()[static_cast<size_t>(bag)];
        r.Max("... on the back (from the chest)", glm::distance(sim.Physics().GetPose(worn.body).pos, sim.Player().ChestWorld()), 0.6f, "m");
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> ItemScenarios() {
    return {
        {"items", Items},
        {"bag_jump", BagJump},
        {"bags_all", BagsAll},
    };
}

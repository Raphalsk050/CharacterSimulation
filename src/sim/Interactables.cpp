// The things the interact key works beyond picking props up: fixtures (a fridge's door, a coffee
// machine), drinks, loot and the bag it goes into; and the journal the missions read.
#include <algorithm>
#include <cmath>

#include "sim/Simulation.h"

namespace loco {

namespace {
// A part's place in its fixture's frame when the fixture is `open` (0..1) open.
Xform PartLocal(const FixturePart& part, float open) {
    const float     k    = SmoothStep01(Saturate(open));
    const glm::quat turn = glm::angleAxis(part.angle * k, SafeNormalize(part.axis, kUp));
    return {part.pivot + turn * (part.center - part.pivot) + part.slide * k, turn};
}
}  // namespace

void Simulation::BuildFixtures() {
    fixtures_.assign(level_.fixtures.size(), Fixture{});
    for (size_t f = 0; f < level_.fixtures.size(); ++f) {
        const LevelFixture& def = level_.fixtures[f];
        for (const FixturePart& part : def.parts) {
            int body = -1;
            if (part.collide) {
                ShapeDesc s;
                s.type = ShapeDesc::Box;
                s.half = part.half;
                // Moved by hand each tick (kinematic): a body that is only placed leaves its
                // bounds in the broadphase where it was made.
                body = physics_->AddBody(s, def.pose * PartLocal(part, 0.0f), 1.0f, Layer::Static, Layer::All, {BodyKind::World, -1, -1, true}, 0.6f, 0.05f);
                physics_->SetKinematic(body, true);
            }
            fixtures_[f].bodies.push_back(body);
        }
    }
}

Xform Simulation::FixturePartPose(int fixture, int part) const {
    const LevelFixture& def = level_.fixtures[static_cast<size_t>(fixture)];
    return def.pose * PartLocal(def.parts[static_cast<size_t>(part)], fixtures_[static_cast<size_t>(fixture)].open);
}

glm::vec3 Simulation::FixtureHandle(int fixture) const {
    const LevelFixture& def = level_.fixtures[static_cast<size_t>(fixture)];
    if (def.parts.empty()) return def.pose.Apply(def.handle);
    // The handle rides on the first part.
    const FixturePart& part = def.parts.front();
    const Xform        now  = PartLocal(part, fixtures_[static_cast<size_t>(fixture)].open);
    return def.pose.Apply(now.pos + now.rot * (def.handle - part.center));
}

int Simulation::FindFixture(const std::string& name) const {
    for (size_t i = 0; i < level_.fixtures.size(); ++i) {
        if (level_.fixtures[i].name == name) return static_cast<int>(i);
    }
    return -1;
}

void Simulation::Log(const std::string& what, const std::string& name, int value) { journal_.push_back({what, name, time_, value}); }

std::string Simulation::TrunkPrompt() const {
    const Car* car = trunkCandidate_ >= 0 ? cars_[static_cast<size_t>(trunkCandidate_)].get() : nullptr;
    if (!car) return "";
    const int part = car->TrunkPart();
    if (!car->TrunkOpen()) return part >= 0 && car->body.Parts()[static_cast<size_t>(part)].jammed ? "boot jammed" : "open boot";
    const int held = characters_[0]->HandProp();
    const std::string count = " (" + std::to_string(car->trunk.size()) + "/" + std::to_string(car->TrunkSlots()) + ")";
    if (held >= 0) return static_cast<int>(car->trunk.size()) < car->TrunkSlots() ? "put " + props_[static_cast<size_t>(held)].def.name + " in the boot" + count : "boot full" + count;
    if (!car->trunk.empty()) return "take " + props_[static_cast<size_t>(car->trunk.back())].def.name + " out" + count;
    return part >= 0 ? "shut boot" : "boot empty";
}

bool Simulation::UseTrunk(int index) {
    Car* car = GetCar(index);
    if (!car || !car->model) return false;
    Character& player = Player();
    const int  part   = car->TrunkPart();
    if (!car->TrunkOpen()) {
        if (car->body.Parts()[static_cast<size_t>(part)].jammed) return false;
        car->body.Drive(part, car->model->parts[static_cast<size_t>(part)].openAngle, 2.5f);
        Note(player.Id(), "trunk_open", -1);
        return true;
    }
    const int held = player.HandProp();
    if (held >= 0) {
        if (static_cast<int>(car->trunk.size()) >= car->TrunkSlots()) return false;
        // Out of the hands and into the boot: out of the world until it is taken out again.
        player.LetGo(held);
        Prop& p = props_[static_cast<size_t>(held)];
        physics_->SetVelocity(p.body, glm::vec3(0.0f), glm::vec3(0.0f));
        physics_->SetKinematic(p.body, true);
        physics_->SetLayer(p.body, Layer::Held, 0);
        physics_->SetPose(p.body, {glm::vec3(0.0f, -500.0f, 0.0f), kQuatIdentity});
        p.inBag          = true;
        p.inTrunk        = index;
        p.noCollideTimer = 0.0f;
        car->trunk.push_back(held);
        Note(player.Id(), "trunk_put", held);
        return true;
    }
    if (!car->trunk.empty()) {
        const int taken = car->trunk.back();
        car->trunk.pop_back();
        Prop& p   = props_[static_cast<size_t>(taken)];
        p.inBag   = false;
        p.inTrunk = -1;
        physics_->SetPose(p.body, {car->TrunkMouth(), car->vehicle.Origin().rot});
        physics_->SetKinematic(p.body, false);
        physics_->SetLayer(p.body, Layer::Prop, kPropCollisionMask);
        physics_->SetVelocity(p.body, glm::vec3(0.0f), glm::vec3(0.0f));
        player.TakeInHand(taken);
        Note(player.Id(), "trunk_take", taken);
        return true;
    }
    if (part < 0) return false;
    car->body.Drive(part, 0.0f, 3.0f);  // (let go of, and latched, once it is down: Simulation's step)
    Note(player.Id(), "trunk_shut", -1);
    return true;
}

int Simulation::Happened(const std::string& what, const std::string& name) const {
    int n = 0;
    for (const JournalEntry& e : journal_) n += e.what == what && (name.empty() || e.name == name) ? 1 : 0;
    return n;
}

void Simulation::Note(int character, const char* what, int prop) {
    if (character != 0 || prop < 0 || prop >= static_cast<int>(props_.size())) return;  // the player's doings
    Log(what, props_[static_cast<size_t>(prop)].def.name, props_[static_cast<size_t>(prop)].def.value);
}

bool Simulation::UseFixture(int fixture) {
    if (fixture < 0 || fixture >= static_cast<int>(fixtures_.size())) return false;
    const LevelFixture& def = level_.fixtures[static_cast<size_t>(fixture)];
    Fixture&            fx  = fixtures_[static_cast<size_t>(fixture)];
    if (def.kind == FixtureKind::Door) {
        fx.target = fx.target > 0.5f ? 0.0f : 1.0f;
        Log(fx.target > 0.5f ? "opened" : "closed", def.name);
        return true;
    }
    if (fx.working) return false;  // it is at it already
    fx.working = true;
    fx.timer   = def.seconds;
    Log("started", def.name);
    return true;
}

void Simulation::UpdateFixtures(float dt) {
    for (size_t f = 0; f < fixtures_.size(); ++f) {
        const LevelFixture& def = level_.fixtures[f];
        Fixture&            fx  = fixtures_[f];
        if (def.kind == FixtureKind::Dispenser) {
            if (!fx.working) continue;
            fx.timer -= dt;
            fx.open   = Saturate(1.0f - fx.timer / std::max(def.seconds, 1e-3f));  // its parts may move while it works
            if (fx.timer <= 0.0f) {
                fx.working = false;
                fx.open    = 0.0f;
                ++fx.made;
                AddProp(def.gives, {def.pose.Apply(def.givesAt), def.pose.rot});
                Log("made", def.gives.name);
            }
            continue;
        }
        if (fx.open == fx.target) continue;
        const float step = dt / std::max(def.seconds, 1e-3f);
        const float next = fx.target > fx.open ? std::min(fx.open + step, fx.target) : std::max(fx.open - step, fx.target);
        // A door does not go through a body: it waits where it is until the way is clear.
        bool blocked = false;
        for (size_t p = 0; p < def.parts.size() && !blocked; ++p) {
            if (!def.parts[p].collide) continue;
            const Xform at = def.pose * PartLocal(def.parts[p], next);
            for (const auto& c : characters_) {
                if (c->InVehicle()) continue;
                for (float y : {0.25f, 0.9f, 1.5f}) {
                    const glm::vec3 l = glm::conjugate(at.rot) * (c->Position() + kUp * y - at.pos);
                    const glm::vec3 q = glm::clamp(l, -def.parts[p].half, def.parts[p].half);
                    if (glm::length(l - q) < 0.30f) blocked = true;
                }
            }
        }
        if (blocked) continue;
        fx.open = next;
        for (size_t p = 0; p < def.parts.size(); ++p) {
            if (fx.bodies[p] >= 0) physics_->MoveKinematic(fx.bodies[p], def.pose * PartLocal(def.parts[p], fx.open));
        }
    }
}

std::string Simulation::InteractPrompt() const {
    const Character& player = *characters_[0];
    if (player.InVehicle() || player.State() != BodyState::Locomotion) return {};
    if (fixtureCandidate_ >= 0) {
        const LevelFixture& def = level_.fixtures[static_cast<size_t>(fixtureCandidate_)];
        const Fixture&      fx  = fixtures_[static_cast<size_t>(fixtureCandidate_)];
        if (def.kind == FixtureKind::Door) return std::string(fx.target > 0.5f ? "Close " : "Open ") + def.noun;
        return fx.working ? def.noun + " at work..." : "Use " + def.noun;
    }
    if (pickCandidate_ >= 0) {
        const Prop& p = props_[static_cast<size_t>(pickCandidate_)];
        if (p.def.bag > 0) return player.WornBag() >= 0 ? std::string() : "Put the bag on";
        if (p.def.value > 0 && player.WornBag() >= 0) return "Take " + p.def.name + " (into the bag)";
        return "Pick up " + p.def.name;
    }
    const int drink = player.DrinkInHand();
    if (drink >= 0 && props_[static_cast<size_t>(drink)].sips > 0) return "Drink (" + std::to_string(props_[static_cast<size_t>(drink)].sips) + " left)";
    return {};
}

}  // namespace loco

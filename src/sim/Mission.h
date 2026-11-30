#pragma once
/**
 * Mission - A list of things to do, in order, each done when something is true of the game.
 *
 * Built from what the simulation already records: its journal (what was opened, made, drunk,
 * looted, which pad was used), where the player stands, what they carry. A test mission is a few
 * lines; the HUD shows the step in hand, and the tests play one through with scripted controls.
 */

#include <functional>
#include <string>
#include <vector>

namespace loco {

class Simulation;

struct Objective {
    std::string                            text;
    std::function<bool(const Simulation&)> done;
};

struct Mission {
    std::string            name, title;
    std::vector<Objective> steps;
    int                    at = 0;  // the step in hand (steps.size(): all done)

    bool Complete() const { return !steps.empty() && at >= static_cast<int>(steps.size()); }
    // The steps are taken in order: one that is already true is passed at once.
    void Update(const Simulation& sim) {
        while (at < static_cast<int>(steps.size()) && steps[static_cast<size_t>(at)].done(sim)) ++at;
    }
    std::string Now() const { return Complete() ? std::string("done") : steps.empty() ? std::string() : steps[static_cast<size_t>(at)].text; }
};

// The test missions (sim/Missions.cpp).
Mission ApartmentMorning();  // open the fridge, make and drink a coffee, put the bag on, take three valuables, leave

}  // namespace loco

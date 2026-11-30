// The test missions: each a few steps, each step a question asked of the simulation.
#include "sim/Mission.h"
#include "sim/Simulation.h"

namespace loco {

Mission ApartmentMorning() {
    Mission m;
    m.name  = "apartment_morning";
    m.title = "A morning at the flat";
    m.steps = {
        {"Open the fridge", [](const Simulation& s) { return s.Happened("opened", "fridge") > 0; }},
        {"Start the coffee machine", [](const Simulation& s) { return s.Happened("started", "coffee_machine") > 0; }},
        {"Take the mug when it is ready", [](const Simulation& s) { return s.Happened("made", "mug") > 0 && s.Happened("took", "mug") > 0; }},
        {"Drink the coffee", [](const Simulation& s) { return s.Happened("drank", "mug") > 0; }},
        {"Put the bag on", [](const Simulation& s) { return s.Happened("wore", "loot_bag") > 0; }},
        {"Take three valuables", [](const Simulation& s) { return s.Happened("looted") >= 3; }},
        {"Leave by the pad at the front door", [](const Simulation& s) { return s.Happened("pad", "apartment_exit") > 0; }},
    };
    return m;
}

}  // namespace loco

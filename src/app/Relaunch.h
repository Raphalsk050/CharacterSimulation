#pragma once

#include <string>

namespace loco {

// Starts the game again with that level ("" the test level, "police", "city"), as this one was
// started. True: it is starting, and this one may close.
bool RelaunchInLevel(const std::string& level);

}  // namespace loco

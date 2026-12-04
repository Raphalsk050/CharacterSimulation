#pragma once
// What the program holds in memory now: in RAM (its working set; what it has committed of its
// own), and on the GPU (what Windows counts as this process's use of the graphics card's own
// memory; and what the driver says is free of it, for every program together: 0 where unknown).
#include <cstddef>

namespace loco {

struct MemoryNow {
    size_t workingSet = 0, privateBytes = 0;
    size_t gpuOwn   = 0;                // bytes of the card's memory this process uses (0: unknown)
    size_t gpuTotal = 0, gpuFree = 0;  // bytes; 0: the driver does not tell
};
MemoryNow ProcessMemory();  // (the driver's part needs the GL context current: call it from the render thread)

}  // namespace loco

#pragma once

#include "tt/bike_motion.h"
#include "tt/field_size.h"
#include "gt4r/sim/rules_near.h"
#include <vector>

namespace tt::motion {
// Directed, six-column tables. Diagonal values are inputs, normally
// zero. Keep inactive entries untouched when bikes leave the race.
using Pairs=gt4r::sim::rules::NearPairs;
struct Traffic {
    std::array<gt4r::sim::rules::NearExtra,Pairs::kCars> driver{};
    std::array<F,Pairs::kCars> draft{};
    Pairs pairs;
};
bool excluded(const Input& b);
Traffic traffic(std::span<const Input> bikes,Pairs pairs,F lap,u8 rule);

// A Revisited field above six entries has no original table to match.
// It keeps the same directed pair values at the width of its own grid
// and visits the pairs in the same slot order.
struct WidePairs {
    size_t count=0;
    std::vector<F> slip;
    std::vector<u8> code;
    void resize(size_t n) {
        count=n;
        slip.assign(n*n,F{});
        code.assign(n*n,0);
    }
};
struct WideTraffic {
    std::vector<gt4r::sim::rules::NearExtra> driver;
    std::vector<F> draft;
};
WideTraffic traffic(std::span<const Input> bikes,WidePairs& pairs,F lap,u8 rule);

struct MovingPart {
    u8 mode,side;
    F position,offset;
};
MovingPart speed_part(const Input& b);
} // namespace tt::motion

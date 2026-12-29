#pragma once
#include "tt/events.h"
#include "gt4r/sim/ai/grid.h"
#include <functional>

namespace tt::race {
struct GridBike {
    std::string car;
    int paint=-1;
    int plate=-1;
};

// TT has one draw stream for event entries, paint and race numbers.
// Its lifetime exceeds a visit to the menus. Tests supply a local stream.
gt4r::sim::ai::RaceRandom& grid_random();
std::vector<GridBike> draw_grid(gt4r::db::SpecDb&,const tour::Event&,GridBike player,
                                int opponents,gt4r::sim::ai::RaceRandom&);
std::vector<GridBike> preview_grid(gt4r::db::SpecDb&,const tour::Event&,gt4r::sim::ai::RaceRandom&);

// Revisited's race field. The disc draws at most three rivals from the
// event's ENEMY_CARS pool. A race here takes up to kEventOpponents, drawn
// from every motorcycle the event's entry rules admit.
using Available=std::function<bool(const tour::Vehicle&)>;
// GENERIC_CAR labels in label order. `available` can drop a motorcycle
// whose files are absent. An event without any entry rule keeps the class
// of its disc pool: the same categories and displacement range.
tour::List field_bikes(const tour::Events&,const tour::Event&,const Available& available={});
std::vector<GridBike> draw_field(gt4r::db::SpecDb&,const tour::Events&,const tour::Event&,GridBike player,
                                 int opponents,gt4r::sim::ai::RaceRandom&,const Available& available={});
std::vector<GridBike> preview_field(gt4r::db::SpecDb&,const tour::Events&,const tour::Event&,
                                    gt4r::sim::ai::RaceRandom&,const Available& available={});
} // namespace tt::race

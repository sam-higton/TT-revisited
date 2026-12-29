#include "tt/race_grid.h"
#include "tt/bike_setup.h"
#include "gt4r/sim/ai/entrant.h"
#include <algorithm>

namespace tt::race {
using gt4r::sim::ai::RaceRandom;

RaceRandom& grid_random() {
    // 370820 initializes +584580 once. 5357F8 uses the Online variant.
    static RaceRandom stream(RaceRandom::kStart,true);
    return stream;
}

static std::vector<GridBike> dress(gt4r::db::SpecDb&,std::vector<GridBike>,size_t first,RaceRandom&);

static std::vector<GridBike> fill_grid(gt4r::db::SpecDb& db,const tour::Event& event,
                                       std::vector<GridBike> grid,int draws,RaceRandom& random) {
    using gt3r::ee::int_to_f;
    using gt3r::ee::to_int;
    const auto& pool=event.grid;
    const auto first=grid.size();
    if(draws<0 || draws>4-int(first) || pool.empty() ||
       (!first && (!draws || event.test() || event.challenge())))
        throw gt3r::FormatError("Invalid TT starting grid for "+event.data.label);
    if(event.test() || event.challenge()) {
        // RaceTrainingInformation 388088 / 114AE8. Slot zero comes from
        // the selection. Later slots take their own rows, clamped to the
        // last. No draws, even when an opponent's paint is unspecified.
        if(event.challenge())grid.front().plate=0;
        for(int i=1;i<=draws;++i) {
            const auto& row=pool[std::min(size_t(i),pool.size()-1)];
            grid.push_back({row.car,std::max(0,row.paint)});
        }
        return grid;
    }
    if(!draws)return grid;

    // 37A958, 36E990 and 3493E8 all pass entry zero to 370788.
    // In 3704E8 the starting index spans the entire pool. Entries for the
    // same GENERIC_CAR as the player begin marked used. When all rows
    // have been used, take the randomly selected row without advancing.
    std::vector<bool> used;
    for(const auto& row:pool)used.push_back(first && row.car==grid.front().car);
    auto left=std::count(used.begin(),used.end(),false);
    for(int i=0;i<draws;++i) {
        size_t index=size_t(to_int(random.next()*int_to_f(int(pool.size()))))%pool.size();
        if(left) {
            while(used[index])index=(index+1)%pool.size();
            used[index]=true;
            --left;
        }
        grid.push_back({pool[index].car,pool[index].paint});
    }

    return dress(db,std::move(grid),first,random);
}

static std::vector<GridBike> dress(gt4r::db::SpecDb& db,std::vector<GridBike> grid,size_t first,RaceRandom& random) {
    using gt3r::ee::int_to_f;
    using gt3r::ee::to_int;
    // 3CB2D0. Include the player's chosen paint when weighing the
    // remaining candidates and draw in entry order, before the plates.
    std::vector<gt4r::sim::Equipment> equipment;
    for(const auto& bike:grid) {
        auto& parts=equipment.emplace_back(stock_bike(db,bike.car));
        parts.set_b(0x18,gt3r::u8(bike.paint));
    }
    gt4r::sim::ai::choose_paints(db,equipment,[&]{return random.next().host();});
    for(size_t i=0;i<grid.size();++i)grid[i].paint=equipment[i].b(0x18);

    // 3CB420 / 535758. Reject a collision with any assigned number,
    // including the player's. A rejection consumes another draw.
    for(size_t i=first;i<grid.size();++i) {
        auto& bike=grid[i];
        if(bike.plate>=0)continue;
        int plate;
        do plate=to_int(int_to_f(5)+int_to_f(95)*random.next());
        while(std::any_of(grid.begin(),grid.end(),[&](const GridBike& b){return b.plate==plate;}));
        bike.plate=plate;
    }
    return grid;
}
std::vector<GridBike> draw_grid(gt4r::db::SpecDb& db,const tour::Event& event,GridBike player,
                                int opponents,RaceRandom& random) {
    return fill_grid(db,event,{std::move(player)},opponents,random);
}

std::vector<GridBike> preview_grid(gt4r::db::SpecDb& db,const tour::Event& event,RaceRandom& random) {
    // RaceArcadeDemoInformation 3398D8 clears +2D0. Its slot 14
    // (339A00) passes first=0 and exclude=-1 to the same drawer.
    return fill_grid(db,event,{},event.data.grid,random);
}
tour::List field_bikes(const tour::Events& book,const tour::Event& event,const Available& available) {
    // An event with no entry rule of its own still has a class. Take it
    // from the disc's rivals: their categories and displacement range.
    const bool open=!event.data.need_car_type && !event.min_cc && !event.max_cc && event.allowed.empty();
    int low=0,high=0;
    bool road=false,racing=false,known=false;
    if(open)for(const auto& row:event.grid) {
        const auto it=book.bikes.find(row.car);
        if(it==book.bikes.end())continue;
        const auto& bike=it->second;
        low=known?std::min(low,bike.cc):bike.cc;
        high=known?std::max(high,bike.cc):bike.cc;
        (bike.racing?racing:road)=true;
        known=true;
    }
    tour::List out;
    for(const auto& [label,bike]:book.bikes) {
        if(!event.accepts(bike) || (available && !available(bike)))continue;
        if(known && (bike.cc<low || bike.cc>high || !(bike.racing?racing:road)))continue;
        out.push_back(label);
    }
    if(!out.empty())return out;
    // Nothing else may enter. Keep the rivals the disc scheduled.
    for(const auto& row:event.grid)
        if(book.bikes.contains(row.car) && std::find(out.begin(),out.end(),row.car)==out.end())out.push_back(row.car);
    return out;
}

// The same stream as 3704E8, over the admitted motorcycles instead of
// the ENEMY_CARS rows. The player's own model waits until every other
// has a place. The list then opens again, so a one-make cup still fills.
static std::vector<GridBike> fill_field(gt4r::db::SpecDb& db,const tour::Events& book,const tour::Event& event,
                                        std::vector<GridBike> grid,int draws,RaceRandom& random,
                                        const Available& available) {
    using gt3r::ee::int_to_f;
    using gt3r::ee::to_int;
    const auto first=grid.size();
    const auto pool=field_bikes(book,event,available);
    if(!event.race() || draws<0 || first+size_t(draws)>size_t(kFieldSeats) || (!first && !draws) || pool.empty())
        throw gt3r::FormatError("Invalid TT starting field for "+event.data.label);
    if(!draws)return grid;
    std::vector<bool> used(pool.size());
    for(size_t i=0;i<pool.size();++i)used[i]=first && pool[i]==grid.front().car;
    auto left=std::count(used.begin(),used.end(),false);
    for(int i=0;i<draws;++i) {
        if(!left) {
            std::fill(used.begin(),used.end(),false);
            left=std::ptrdiff_t(pool.size());
        }
        // An even chance for each model still without a place. The disc
        // steps on from a used row, which favours the one after a run.
        size_t pick=size_t(to_int(random.next()*int_to_f(int(left))))%size_t(left);
        size_t index=0;
        while(used[index] || pick--)++index;
        used[index]=true;
        --left;
        // The race chooses every colour, so repeated models differ.
        grid.push_back({pool[index],-1});
    }
    auto out=dress(db,std::move(grid),first,random);
    // A model without a colour table keeps its only paint.
    for(size_t i=first;i<out.size();++i)
        if(const int paints=book.bikes.at(out[i].car).paints;out[i].paint<0 || out[i].paint>=paints)out[i].paint=0;
    return out;
}

std::vector<GridBike> draw_field(gt4r::db::SpecDb& db,const tour::Events& book,const tour::Event& event,GridBike player,
                                 int opponents,RaceRandom& random,const Available& available) {
    return fill_field(db,book,event,{std::move(player)},opponents,random,available);
}

std::vector<GridBike> preview_field(gt4r::db::SpecDb& db,const tour::Events& book,const tour::Event& event,
                                    RaceRandom& random,const Available& available) {
    return fill_field(db,book,event,{},event.field(),random,available);
}
} // namespace tt::race

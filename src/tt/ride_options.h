#pragma once

#include "gt4r/menu/game_settings.h"
#include "base/ee_float.h"
#include "tt/ride_log.h"
#include "gt4r/race/split_battle.h"
#include <algorithm>

namespace tt::options {
using gt4r::menu::GameState;

// 33B2D0 and 33B310. TT retains the option names from GT4 but
// substitutes the bike's riding cameras for the three car cameras.
inline int camera_id(const GameState& game,int player) {
    const auto option=game.option_text(player?"view_type_2p":"view_type");
    return option=="OVERLOOK"?1:option=="BONNET"?6:0;
}

inline bool store_camera(GameState& game,int player,int id) {
    // Extra host views have no corresponding MOption value.
    if(id!=0 && id!=6 && id!=1)return false;
    const std::string name=id==1?"OVERLOOK":id==6?"BONNET":"SUBJECTIVE";
    if(camera_id(game,player)==id)return false;
    game.options[player?"view_type_2p":"view_type"]=name;
    if(!player)game.options["view_type_1p"]=name; // 15E0F8 is both getters
    return true;
}

inline bool store_picture(GameState& game,bool replay,const std::array<int,4>& picture) {
    const char* key=replay?"replay_color_correction":"race_color_correction";
    auto text=gt4r::menu::picture_text(picture);
    if(game.option_text(key)==text)return false;
    game.options[key]=std::move(text);
    return true;
}

// RaceDisplay 351850..3518AC uses the power conversion at 4394E8,
// then cvt.w.s and the unit label at 439200. Keep fractional PS until then.
inline std::string power(float ps,const GameState::Unit& unit,const char* gap="") {
    using gt3r::ee::F;
    return std::to_string(gt3r::ee::to_int(F(ps)*F(unit.factor)))+gap+unit.name;
}

} // namespace tt::options

namespace tt::game {
// 15E498, 10AFD0 and 10A610. Bindings belong to the host editor.
// The riding mode and steering switches belong to each race entry.
inline void rider_options(RidePlan& ride,const gt4r::menu::GameState& game) {
    ride.strict_judgment=game.option_int("strict_judgment")!=0;
    ride.active_steering=0;
    ride.steering_type={};
    for(int i=0;i<(ride.split()?2:1);++i) {
        ride.control_mode(i,game.option_text(i?"professional_control_2p":"professional_control_1p"));
        const auto kind=game.option_text(i?"steering_assist_2p":"steering_assist_1p");
        ride.steering_type[i]=kind=="PROFESSIONAL"?1:kind=="SIMULATION"?2:0;
        if(game.option_int(i?"active_steering_2p":"active_steering_1p"))ride.active_steering|=1u<<i;
    }
}

// 113FA8 and 114A00 dispatch Retry as a new Start. Battle reuses
// its entries instead. Saved replays already have their own settings.
inline void attempt_controls(RidePlan& ride,const gt4r::menu::GameState& game,bool guide) {
    if(ride.mode!=Mode::License && ride.mode!=Mode::Challenge)return;
    if(guide && ride.mode==Mode::License) {
        // 1143D8 -> 10B6D0 -> 376878 reads the recording's controls.
        // Our generated pad stream assumes Normal and automatic gears.
        ride.manual=false;
        ride.control_mode(0,"NORMAL");
        ride.strict_judgment=false;
        ride.active_steering=0;
        ride.steering_type={};
    } else {
        // 1141E8 and 114B70 -> 10AF68 and 10B070.
        rider_options(ride,game);
        ride.manual=!gt4r::menu::settings_of(game).automatic;
    }
    if(ride.mode!=Mode::License)return;
    // 114214 -> 382A88, 114220 -> 3826E0. Preset 1 retains
    // the rider height. The generated guide uses the same form.
    ride.gear.form=riding::form(riding::preset(1,ride.gear.height));
}

// 10A500 and 3755C8. The menu's placeholder sample_entry_1 does not
// supply the two-player race rules. The two transmissions are separate
// Riding Options choices, independent of the global automatic_gear.
inline void battle_options(RidePlan& ride,const gt4r::menu::GameState& game,bool manual,bool manual2) {
    const auto split=gt4r::race::SplitRules::from_options(game.options);
    ride.laps=std::clamp(split.laps,1,99);
    ride.handicap=std::clamp(split.handicap,-1000,1000);
    ride.boost=std::clamp(split.boost,0,2);
    ride.tire_damage=std::clamp(split.tire_damage,0,2);
    ride.manual=manual;
    ride.manual2=manual2;
    ride.mode=Mode::Battle;
    ride.standing=true;
    ride.plates=no_plates();
    ride.plates[0]=1,ride.plates[1]=2; // 10A668 and 10A67C
}
} // namespace tt::game

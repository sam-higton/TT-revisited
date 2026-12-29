#include "tt/rider_edit.h"

#include <algorithm>

namespace tt::tour {
using gt3r::FormatError;
using std::string;

Tune SheetControl::change(int next) const {
    if(next<low || next>high)throw FormatError("Setting outside this motorcycle's range");
    return edit(next);
}

std::vector<SheetControl> sheet_controls(gt4r::db::SpecDb& db,const string& label,const Tune& tune) {
    using E=gt4r::sim::Equipment;
    using Unit=SheetControl::Unit;
    const E stock=stock_bike(db,label);
    const E sheet=tour::apply(db,stock,tune);
    std::vector<SheetControl> result;
    bool adjustable=false;
    for(const auto& a:adjustments(db,stock)) {
        const bool speed=a.setting==&Tune::gear;
        adjustable|=speed;
        result.push_back({a.name,speed?Unit::Speed:Unit::Level,a.value(tune),a.low,a.high,
            [=,&db](int v){
                auto out=tune;
                if(!speed) {
                    out.*a.setting=v==a.stock?0:v;
                    return out;
                }
                // 134408 records the current Final and regenerates
                // forward ratios. A later edit of Final does neither.
                auto eq=sheet;
                eq.set_b(E::GearSlider,gt3r::u8(v));
                garage_auto(db,eq);
                return changes(db,stock,eq);
            },{}});
    }
    if(adjustable) {
        const auto range=garage_gear_range(db,sheet);
        auto ratio=[&](string name,int limit,int offset) {
            const int low=range.at(limit),high=range.at(limit+1);
            if(low<=0 || low>=high)return;
            result.push_back({name,Unit::Ratio,sheet.h(offset),low,high,
                [=,&db](int v) {
                    auto eq=sheet;
                    eq.set_h(offset,gt3r::u16(v));
                    return changes(db,stock,eq);
                },{}});
        };
        ratio("Final drive",0,E::FinalDrive);
        for(int i=1;i<=range[4] && i<=int(tune.ratios.size());++i)
            ratio("Gear "+std::to_string(i),7+2*i,E::GearRatios+2*i);
    }
    for(const auto& part:part_choices(db,stock)) {
        const auto field=part.setting;
        const bool exhaust=field==&Tune::exhaust;
        const char* name=exhaust?"Exhaust":field==&Tune::front_tire?"Front tire":"Rear tire";
        std::vector<string> labels;
        int active=0;
        for(const auto category:part.categories) {
            static const std::array<string,5> tires{"Street (ST)","Performance (PR)","Hard (H)","Medium (M)","Soft (S)"};
            if((tune.*field?tune.*field-1:part.stock)==category)active=int(labels.size());
            labels.push_back(exhaust?(category?"Sports":"Normal"):tires.at(category));
            if(category==part.stock)labels.back()+=" (stock)";
        }
        result.push_back({name,Unit::Part,active,0,int(labels.size())-1,
            [part,tune](int index) {
                auto out=tune;
                const int cat=part.categories.at(size_t(index));
                out.*part.setting=cat==part.stock?0:cat+1;
                return out;
            },std::move(labels)});
    }
    return result;
}

void RiderEdit::remove_time(const string& course,size_t index) {
    auto it=rider.course_times.find(course);
    if(it==rider.course_times.end() || index>=it->second.size())throw FormatError("Unknown course ranking");
    auto& top=it->second;
    top.erase(top.begin()+index);
    if(top.empty())rider.course_times.erase(it);
}

void RiderEdit::result(const string& key,int place,int medal) {
    if(!place && !medal && !rider.records.contains(key))return;
    auto& r=rider.records[key];
    r.place=place;
    r.medal=medal;
    // Leave counters and independent presentation history alone.
    // Do not queue an award for an edit made outside a race.
    if(!place)r.present=15;
}

void RiderEdit::lesson(const string& key,int medal) {
    if(!events().event(key).test() || medal<0 || medal>3)throw FormatError("Invalid license medal");
    result(key,medal?1:0,medal);
}

void RiderEdit::promote(int medal,int level,bool open_only) {
    if(level<0 || level>4 || medal<1 || medal>3)throw FormatError("Invalid class or medal");
    for(int c=1;c<=4;++c) {
        if(level && c!=level)continue;
        for(int n=1;n<=10;++n) {
            if(open_only && c==4 && n==10)continue;
            const auto key=events().test(c,n);
            if(rider.result(key).medal<medal)lesson(key,medal);
        }
    }
}

void RiderEdit::open_school(bool collect_gear) {
    // PresentRoot.license checks the lowest medal of all ten tests,
    // even with no pending race result. Restrict immediate delivery to
    // newly earned bronze classes. A previous pending award stays live.
    std::set<string> before;
    for(int i=1;i<=3;++i)if(!rider.class_medal(i))before.insert("lt"+std::to_string(i));
    promote(1,0,true);
    if(!collect_gear)return;
    for(size_t i=0;i<events().prizes.size();++i) {
        const auto& row=events().prizes[i];
        if(row.condition!="license" || !before.contains(row.event) || rider.displayed.contains(int(i)))continue;
        if(row.kind=="equip")rider.closet.insert(row.kit.begin(),row.kit.end());
        else if(row.kind!="paper")continue;
        rider.displayed.insert(int(i));
        rider.received.insert(int(i));
    }
}

void RiderEdit::license_time(const string& key,u32 ms) {
    const auto& test=events().event(key);
    if(!test.test() || ms>=359999999)throw FormatError("Invalid test time");
    if(!ms) {
        rider.rankings.erase(key);
        if(rider.records.contains(key))rider.records.at(key).best=0;
        return;
    }
    const auto medal=test.medal(ms);
    if(!medal)throw FormatError("The time must meet the bronze target");
    auto& top=rider.rankings[key];
    if(top.empty())top.emplace_back();
    top.front()={ms,0,medal};
    std::stable_sort(top.begin(),top.end(),[](auto a,auto b){return a.ms<b.ms;});
    auto& record=rider.records[key];
    record.best=top.front().ms;
    lesson(key,std::max(record.medal,top.front().medal));
}

void RiderEdit::race(const string& key,int place) {
    const auto& e=events().event(key);
    if(e.test() || place<0 || place>(e.challenge()?1:kFieldSeats))throw FormatError("Invalid finishing position");
    if(rider.challenge==key && place!=1)throw FormatError("Collect the pending prize before clearing this win");
    result(key,place,place?rider.result(key).medal:0);
}

std::vector<PrizeOffer> RiderEdit::prizes() const {
    // PresentRoot.makeEntitledPresentListByProject walks the disc list in
    // order. A class award uses getByRace. An event bike uses ownership.
    const auto& book=events();
    std::vector<PrizeOffer> result;
    std::map<string,size_t> index;
    for(size_t i=0;i<book.prizes.size();++i) {
        const auto& part=book.prizes[i];
        const auto& key=part.event;
        const bool challenge=part.condition=="challenge";
        if(challenge && std::find(book.challenges.begin(),book.challenges.end(),key)==book.challenges.end())continue;
        const int school=key.size()==3 && key.starts_with("lt")?key.back()-'0':0;
        const auto r=rider.result(key);
        // A championship number uses the last classification, not the
        // best result. Never replay a number offer from a different cup.
        if(part.kind=="decken" || !part.earned(r.place,school?rider.class_medal(school):0))continue;
        const bool bike=part.kind=="car" || part.kind=="specialcar";
        if(bike && !school) {
            const auto& owned=rider.garage;
            if(part.paint>=0?rider.owns(part.item,part.paint):
               owned.contains(part.item) && owned.at(part.item).size()>=size_t(book.bikes.at(part.item).paints))continue;
        }
        auto [at,added]=index.try_emplace(key,result.size());
        if(added) {
            auto& offer=result.emplace_back();
            offer.key=key;
            offer.challenge=challenge;
            offer.school=school;
            offer.waiting=school || r.present!=15;
        }
        auto& offer=result[at->second];
        offer.rows.push_back(int(i));
        if(bike)offer.bike=part.item;
        if(!part.kit.empty())offer.gear=true;
        if(part.kind=="movie")offer.ending=true;
        if(school && rider.displayed.contains(int(i)))offer.waiting=false;
    }
    return result;
}

void RiderEdit::offer(const string& key,int paint) {
    const auto list=prizes();
    const auto it=std::find_if(list.begin(),list.end(),[&](const auto& row){return row.key==key;});
    if(it==list.end())throw FormatError("No earned prize for this result");
    if(it->waiting)throw FormatError("This prize is already waiting in TT Mode");
    if(!rider.cup.series.empty())throw FormatError("Finish or retire from the championship first");
    if(it->challenge) {
        // PresentRoot.challenge compares both car_code and car_color. The
        // game has just one such pair even if several tests have been won.
        if(!rider.challenge.empty())throw FormatError("Collect the waiting Challenge motorcycle first");
        if(paint<0 || paint>=events().bikes.at(it->bike).paints || rider.owns(it->bike,paint) ||
           events().event(key).grid.front().car!=it->bike)throw FormatError("Choose an unowned Challenge color");
        rider.challenge=key;
        rider.challenge_paint=paint;
    } else if(paint!=-1)throw FormatError("Only Challenge awards take a chosen paint");
    if(!it->school) {
        // Ordinary rounds have no number prompt. For a championship,
        // preserve any outstanding real classification. Otherwise clear
        // stale placement before re-presenting a best result.
        const auto& series=events().series;
        if(rider.last_place && std::any_of(series.begin(),series.end(),
           [&](const auto& cup){return cup.championship==key;})) {
            for(const auto& cup:series)
                if(!cup.championship.empty() && rider.result(cup.championship).present!=15)
                    throw FormatError("Collect the waiting championship prize first");
            rider.last_place=0;
        }
        auto& r=rider.records.at(key);
        r.present=result_code(r.place);
    }
    for(int id:it->rows) {
        rider.displayed.erase(id);
        rider.received.erase(id);
    }
}

void RiderEdit::arcade(const string& label,bool available) {
    if(!events().bikes.contains(label))throw FormatError("Unknown motorcycle");
    if(events().arcade_start.contains(label))return;
    if(available)rider.arcade_unlocks.insert(label);
    else rider.arcade_unlocks.erase(label);
}

void RiderEdit::grant(const string& label,int paint) {
    const auto& bike=events().bikes.at(label);
    if(paint<0 || paint>=bike.paints)throw FormatError("Unknown paint");
    if(rider.owns(label,paint))return;
    if(rider.bike_count()>=gt4r::menu::GameState::kGarageSize)throw FormatError("The garage is full");
    rider.garage[label].try_emplace(paint);
    if(rider.selected.empty())select(label,paint);
}

void RiderEdit::fill_garage() {
    const auto count=std::count_if(events().bikes.begin(),events().bikes.end(),
        [&](const auto& entry){return !rider.garage.contains(entry.first);});
    if(rider.bike_count()+size_t(count)>gt4r::menu::GameState::kGarageSize)
        throw FormatError("Insufficient garage space for all models");
    for(const auto& [label,bike]:events().bikes)if(!rider.garage.contains(label))grant(label,0);
}

bool RiderEdit::favorite(const string& label) const {
    const auto& list=rider.favorite_bikes;
    return std::find(list.begin(),list.end(),label)!=list.end();
}
void RiderEdit::favorite(const string& label,bool enabled) {
    if(!events().bikes.contains(label))throw FormatError("Unknown motorcycle");
    auto& list=rider.favorite_bikes;
    if(!enabled)std::erase(list,label);
    else if(!favorite(label)) {
        if(list.size()>=gt4r::menu::GameState::kFavoriteLimit)throw FormatError("The favorites list is full");
        list.push_back(label);
    }
}

void RiderEdit::select(const string& label,int paint) {
    if(!rider.owns(label,paint))throw FormatError("The motorcycle is not in this garage");
    if(!rider.cup.series.empty())throw FormatError("Finish or retire from the series before switching motorcycles");
    rider.selected=label;
    rider.selected_paint=paint;
}

void RiderEdit::remove(const string& label,int paint) {
    if(!rider.owns(label,paint))throw FormatError("The motorcycle is not in this garage");
    if(rider.selected==label && rider.selected_paint==paint)
        throw FormatError("Select a different motorcycle before removing this one");
    if(!rider.cup.riders.empty() && rider.cup.riders.front()==label)
        throw FormatError("This motorcycle is entered in a series");
    auto& colors=rider.garage.at(label);
    colors.erase(paint);
    if(colors.empty())rider.garage.erase(label);
}

bool RiderEdit::wearing(const string& model)const {
    auto worn=[&](const Gear& g) {
        return g.suit==model || g.gloves==model || g.helmet==model || g.pants==model || g.boots==model;
    };
    return worn(rider.gear) || std::any_of(rider.outfits.begin(),rider.outfits.end(),worn);
}
void RiderEdit::clothing(const string& model,bool owned) {
    if(!events().gear.contains(model))throw FormatError("Unknown riding gear");
    if(owned)rider.closet.insert(model);
    else {
        if(wearing(model))throw FormatError("Remove this item from your outfits first");
        rider.closet.erase(model);
        rider.new_items.erase(model);
    }
}

void RiderEdit::kit() {
    for(const auto& [id,e]:events().gear)if(e.kind>=1 && e.kind<=6)clothing(id,true);
}

void RiderEdit::height(int cm) {
    if(cm<160 || cm>190)throw FormatError("Rider height must be between 160 and 190 cm");
    rider.height=rider.gear.height=cm;
    for(auto& gear:rider.outfits)gear.height=cm;
}
} // namespace tt::tour


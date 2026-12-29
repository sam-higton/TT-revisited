#pragma once
#include "tt/menu_api.h"
#include <functional>

namespace tt::tour {
// Expose a native TT rider slot to the disc's memory-card, garage,
// race-record and license-record pages. The GT4R files stay separate.
class Card {
    gt4r::menu::Runtime& rt;
    Menu& data;
    const Events& book;
    gt4r::db::SpecDb& database;
    Saves saves;
    gt3r::Bytes empty_license,empty_courses;
    std::string file;
    bool keep_once=false;
    Progress snapshot() const;
    void write(Progress);
    void update(Progress);
    void publish(const Progress&,bool load);
public:
    Progress profile;
    Card(gt4r::menu::Runtime&,Menu&,const Events&,gt4r::db::SpecDb&,std::string dir);
    bool active() const{return !file.empty();}
    bool resume();
    void store(); // explicit memory-card Save and Save New
    void checkpoint(); // transition or result, subject to Auto Save
    void collect();
    void begin(const std::string& series,const List& riders,std::vector<int> paints,
               Plates plates=no_plates());
    void keep_in_memory() {keep_once=true;}
    void start_event();
    void close_visit(Distance last={},bool retire=false);
    void start_license();
    enum class Course {FreeRun=1,Practice=3,Photo=4};
    void close_course(Course,const std::string& course,u32 visit_best,Distance last);
    void trial(const Finish&,const std::string& course,u32& visit_best,bool free_run);
    Award record(const Finish&,bool series,const std::string& course);
};
} // namespace tt::tour

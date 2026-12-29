// Synthetic kinematics, no disc required.
#include "tt/bike_physics.h"
#include "tt/bike_parameters.h"
#include "tt/bike_tire.h"
#include "tt/bike_suspension.h"
#include "tt/bike_body.h"
#include "tt/bike_forces.h"
#include "tt/bike_drive.h"
#include "tt/bike_controls.h"
#include "tt/bike_view.h"
#include "tt/course_camera.h"
#include "tt/bike_meter.h"
#include "tt/bike_contact.h"
#include "tt/bike_events.h"
#include "tt/bike_hull.h"
#include "tt/bike_traffic.h"
#include "tt/bike_driver.h"
#include "tt/race_timing.h"
#include "tt/race_input.h"
#include "tt/race_recording.h"

#include <cmath>
#include <iostream>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

namespace {
void near(double value, double expected, const char* what) {
    if (!(std::abs(value - expected) < 1e-6)) throw std::runtime_error(what);
}

void test_input() {
    using namespace tt::input;
    PadSample raw;
    raw.axes[2]=0;
    raw.axes[3]=36;
    raw.axes[1]=255;
    raw.axes[10]=45;
    raw.buttons=0x4400;
    auto port=calibrate(raw);
    near(port.axis[2],0,"Left stop");
    near(port.axis[20],255,"Split left stop");
    near(port.axis[3],51,"Forward dead zone ramp");
    near(port.axis[22],153,"Calibrated half");
    auto drive=read_pad(port,{},0);
    near(drive.menu,16,"Menu confirm");
    near(drive.frame.steer,4096,"Left stick steering");
    near(drive.frame.throttle,4096,"Cross pressure saturates");
    near(drive.frame.brake,4096,"Right stick down");
    near(drive.frame.shift,-1,"Downshift");
    near(drive.frame.nitrous,2,"Forward weight request");
    raw.axes[2]=165;
    raw.axes[3]=90;
    raw.buttons=0x50;
    port=calibrate(raw);
    near(port.axis[2],128,"Positive edge of centre");
    near(port.axis[3],128,"Negative edge of centre");
    near(read_pad(port,{},0).frame.nitrous,0,"Opposing requests");
    near(read_pad(port,{},1).views,12,"Viewer directions");
    near(read_pad(port,{},3).replay,96,"Transport directions");
    raw.axes[5]=1;
    near(read_pad(calibrate(raw),{},2).frame.steer,48,"Pressure direction remains active");
    namespace host=gt4r::input;
    host::Controllers saved;
    const auto ds=host::Device::DualShock2;
    const auto first=PadSettings::from(saved.port[0]);
    near(first.axes==PadSettings{}.axes && first.buttons==PadSettings{}.buttons,1,"TT controller defaults");
    auto& port2=saved.port[1];
    host::set_button(port2.of(ds),ds,"CROSS",host::ButtonAction::BackView);
    host::set_button(port2.of(ds),ds,"CIRCLE",host::ButtonAction::Accel);
    host::set_axis(port2.of(ds),ds,"LX",host::AxisAction::None);
    host::set_axis(port2.of(ds),ds,"RX",host::AxisAction::Steer);
    host::set_axis(port2.of(ds),ds,"RYF",host::AxisAction::Brake);
    host::set_axis(port2.of(ds),ds,"RYL",host::AxisAction::Accel);
    host::set_option(port2,"VIBRATION",false);
    const auto restored=host::port_from_text(host::port_text(port2));
    const auto second=PadSettings::from(restored);
    near(second.preset,0,"Edited controller");
    near(host::get_option(restored,"VIBRATION"),0,"Second player vibration");
    near(host::get_option(saved.port[0],"VIBRATION"),1,"First player vibration");
    near(host::axis_action_name(host::AxisAction(second.axes[6]))=="ANALOG_RIDER_FORE",1,"Axis action name");
    near(host::button_action_name(host::ButtonAction(second.buttons[3]))=="BUTTON_RIDER_AFT",1,"Button action name");
    PadSample rebound;
    rebound.axes[0]=0;
    rebound.axes[1]=0;
    rebound.buttons=0x4000;
    rebound.axes[10]=255;
    auto sample=calibrate(rebound);
    const auto one=read_pad(sample,first,0),two=read_pad(sample,second,0);
    near(one.frame.throttle,4096,"Classic throttle");
    near(one.frame.brake,0,"Default stick direction");
    near(one.frame.steer,0,"Default steering stick");
    near(two.frame.throttle,0,"Reassigned throttle");
    near(two.frame.brake,4096,"Inverted stick pedals");
    near(two.frame.steer,4096,"Steer with right stick");
    near(two.frame.nitrous,8,"Look back on Cross");
    near(rider_actions(true,true,true,true),9,"Cancel both posture inputs");
    near(rider_actions(false,true,false,false),2,"Modern rider forward");
    near(rider_actions(true,false,true,false),5,"Modern rider back with tuck");
    // Modern controls mark a centered stick as no analog input.
    // Only the key ramp should survive a release.
    DigitalSteering keys;
    gt4r::sim::rules::PadFrame f;
    f.steer=2;
    keys.apply(f);
    near(f.steer,348,"Digital key attack");
    f={};
    f.steer=-2;
    keys.apply(f);
    near(f.steer,0,"Change direction");
    for(int i=0;i<8;++i) {
        f={};
        f.steer=2;
        keys.apply(f);
    }
    f={};
    keys.apply(f);
    near(f.steer,2171,"Digital key release");
    f.flags=3;
    f.steer=4096;
    keys.apply(f);
    near(f.steer,4096,"Analog overrides held key");
    f={};
    f.flags=2;
    keys.apply(f);
    near(f.steer,0,"Stick centered without residual steering");
    near(f.flags,2,"Stick centered analog bit");
    using tt::recording::PadRecord;
    using tt::recording::play;
    for(int n:{1,2,5,6,7,8,15,16,31,63,64,65,127,128,255,256,1000}) {
        std::vector<PadRecord> frames(n);
        auto verify=[&]{
            auto sentinel=frames.back();
            sentinel.bytes[7]^=1;
            const auto data=gt4r::replay::encode_stream(frames,sentinel);
            if(play(data)!=frames) throw std::runtime_error("TT last run");
        };
        verify();
        for(auto& frame:frames) frame.bytes[7]=3;
        verify();
        frames.back().bytes[4]=16;
        verify();
    }
    // Eleven idle updates occupy 22 bits. A live recorder still has
    // those bits in memory, independent of the completed byte count.
    const gt3r::Bytes resident{12,0,0,0,8,0,0,0,0,0,0};
    if(tt::recording::play_buffer(resident)!=std::vector<PadRecord>(11))
        throw std::runtime_error("TT resident controller tail");
    try {
        (void)tt::recording::play_buffer(gt3r::ByteSpan(resident).first(10));
        throw std::runtime_error("Read past controller capacity");
    } catch(const gt3r::FormatError&) {}
    for(auto bad: {gt3r::Bytes{},gt3r::Bytes{3,0,0,0,9,0,0,0},gt3r::Bytes{12,0,0,0,8,0,0,0},
                  gt3r::Bytes{4,0,0,0,9,0,0,0,255}}) {
        try {
            (void)play(bad);
            throw std::runtime_error("Accepted malformed recording");
        } catch(const gt3r::FormatError&) {}
    }
}

void test_timing() {
    using namespace tt::timing;
    Clock clock{0, 0};
    clock.advance(true, false);
    clock.advance(false, true);
    near(clock.race, 0, "Rolling hold");
    near(clock.elapsed, 50, "Running simulation");
    clock.advance(false, false);
    near(clock.race, 50, "Start line releases the clock");
    Field q{4,F(1000.f),false,false,{1,2,3,0},{}};
    for (int i=0;i<4;++i) {
        auto& r=q.riders[i];
        r.station=F(float((4-i)*40));
        r.crossings=1;
        r.source=i==0?0:2;
    }
    q.rank();
    near(q.order[0],0,"Player leading");
    Pace p{F(.1f),F(50.f),F(200.f),F(.05f),F(50.f),F(200.f),F(1.f),
           F(60.f),F(0.f),F(5.f),F(.02f)};
    auto times=q.pace(p,3);
    near(times.factor[1].host(),1,"Anchor within dead band");
    near(times.factor[2].host(),.98,"Group interval");
    near(times.factor[3].host(),.98,"Use adjacent gap and common base");
    auto& r=q.riders[0];
    r.station=F(1.f);
    r.stamp=1000;
    Course course{F(1000.f),F{},F{}};
    auto lap=cross(course,r,F(999.f),2,0,3999);
    near(lap.count,1,"Forward crossing");
    near(lap.gates[0].ms,1341,"Substep time");
    near(lap.gates[0].duration,341,"Subtract previous timestamp");
    near(ends(3,1341,2,0,true,false),false,"Exact lap count");
    near(ends(1,1341,2,0,false,true),true,"Lapped finish");
    near(ends(1,60000,0,1,false,false),false,"Leader ends timed race");
    auto z=score(r,1341,341,600,1,1,1,1,0,true,false,false);
    near(z.best,600,"Invalidated lap");
    near(z.driver,5,"Finish driver");
    r.back=1;
    auto cancel=cross(course,r,F(999.f),2,0,3999);
    near(cancel.count,0,"Cancel reverse crossing");
    near(cancel.back,0,"Reverse debt consumed");
    r.station=F(999.f);
    r.back=250;
    near(cross(course,r,F(1.f),0,0,0).back,250,"Reverse saturation");
    Split s{};
    SectorTime sectors[2];
    gt3r::u32 last[2]{120,110};
    s.record(0,2,700,last[0],sectors[0]);
    s.record(1,2,600,last[1],sectors[1]);
    near(sectors[0].best,580,"First rider sector");
    near(sectors[1].best,490,"Second rider sector");
    near(sectors[1].best_lap,2,"Best sector lap");
    near(last[0],700,"First rider's next reference");
    near(s.time[0],600,"Substep sort");
    near(s.time[1],700,"Keep previous timestamp");
    near(s.slot[0],1,"Earlier arrival replaces first ID");
    near(s.slot[1],Split::unused,"Unwritten second ID stays unused");
}

// A field above six entries takes the wide pair pass and split table.
// Neither has an original to match, so compare them with the six-seat
// pass on the same bikes.
void test_wide_field() {
    using namespace gt3r;
    using namespace tt::motion;
    using Near=gt4r::sim::rules::NearExtra;
    constexpr size_t total=tt::kFieldSeats;
    std::vector<Bytes> state(total,Bytes(0x90c)),params(total,Bytes(0x1168)),driver(total,Bytes(0xf0));
    Bytes tune(0x6600);
    std::vector<Input> bikes;
    for(size_t i=0;i<total;++i) {
        params[i][0x30]=1;
        write_le(params[i],0,1.f);
        write_le(params[i],4,1.f);
        write_le(params[i],8,.7f);
        write_le(params[i],12,1.2f);
        state[i][0x460]=u8(i);
        write_le(state[i],20,1.f); // forward +Z
        write_le(state[i],24,1.f); // lateral +X
        bikes.push_back({{state[i]},{params[i]},{driver[i]},{tune},{}});
    }
    // Bike i trails bike i-1 by `gap`. A distant bike meets nobody.
    const auto place=[&](size_t i,float gap,float spread,bool distant) {
        const float along=distant?10000.f*float(i):-gap*float(i);
        write_le(state[i],0,distant?0.f:spread*float(int(i%3)-1));
        write_le(state[i],8,along);
        write_le(state[i],0x4c4,2000.f+along);
        write_le(state[i],0x55c,50.f);
        write_le(state[i],0x66c,50.f+.75f*float(i));
    };
    const auto same=[](const Near& a,const Near& b) {
        return a.contact.bits==b.contact.bits && a.zone==b.zone && a.follow==b.follow && a.threat==b.threat &&
            a.gap_left.bits==b.gap_left.bits && a.gap_right.bits==b.gap_right.bits &&
            a.threat_gap.bits==b.threat_gap.bits && a.threat_rate.bits==b.threat_rate.bits && a.chain==b.chain;
    };
    const F lap(4000.f);
    const std::span<const Input> all(bikes);
    int followed=0,drafted=0,coded=0;
    for(size_t n=2;n<=size_t(Pairs::kCars);++n)
        for(const u8 rule:{u8(0),u8(6)})
            for(const float gap:{3.f,8.f,20.f,45.f,120.f}) {
                for(size_t i=0;i<n;++i)driver[i][0x51]=0xff;
                Pairs narrow{};
                WidePairs wide;
                wide.resize(n);
                for(int step=0;step<4;++step) {
                    for(size_t i=0;i<n;++i)place(i,gap*(1.f-.2f*float(step)),.3f,false);
                    const auto a=traffic(all.first(n),narrow,lap,rule);
                    const auto b=traffic(all.first(n),wide,lap,rule);
                    narrow=a.pairs;
                    for(size_t i=0;i<n;++i) {
                        if(!same(a.driver[i],b.driver[i]) || a.draft[i].bits!=b.draft[i].bits)
                            throw std::runtime_error("Wide traffic differs from the six-seat pass");
                        for(size_t j=0;j<n;++j) {
                            if(a.pairs.slip[i][j].bits!=wide.slip[i*n+j].bits || a.pairs.code[i][j]!=wide.code[i*n+j])
                                throw std::runtime_error("Wide pair table differs from the six-seat pass");
                            coded+=a.pairs.code[i][j]!=0;
                        }
                        followed+=a.driver[i].follow!=0xff;
                        drafted+=a.draft[i].bits!=0;
                        driver[i][0x51]=a.driver[i].follow;
                    }
                }
            }
    // The comparison means little unless the bikes interacted.
    if(!followed || !drafted || !coded)throw std::runtime_error("Traffic fixture never interacted");

    // Seven distant bikes leave the first six as they were alone.
    for(size_t i=0;i<total;++i)driver[i][0x51]=0xff;
    Pairs narrow{};
    WidePairs wide;
    wide.resize(total);
    for(int step=0;step<4;++step) {
        for(size_t i=0;i<total;++i)place(i,6.f-float(step),.3f,i>=size_t(Pairs::kCars));
        const auto a=traffic(all.first(Pairs::kCars),narrow,lap,0);
        const auto b=traffic(all,wide,lap,0);
        narrow=a.pairs;
        if(b.driver.size()!=total || b.draft.size()!=total)throw std::runtime_error("Wide traffic size");
        for(size_t i=0;i<total;++i) {
            if(i>=size_t(Pairs::kCars)) {
                if(b.draft[i].bits || b.driver[i].follow!=0xff || b.driver[i].chain)
                    throw std::runtime_error("Distant bike found company");
                continue;
            }
            if(!same(a.driver[i],b.driver[i]) || a.draft[i].bits!=b.draft[i].bits)
                throw std::runtime_error("Distant bikes changed the first six");
            for(size_t j=0;j<size_t(Pairs::kCars);++j)
                if(a.pairs.slip[i][j].bits!=wide.slip[i*total+j].bits || a.pairs.code[i][j]!=wide.code[i*total+j])
                    throw std::runtime_error("Distant bikes changed the first six pairs");
            driver[i][0x51]=a.driver[i].follow;
        }
    }

    // A full train: everyone behind the leader drafts and sees its neighbor.
    for(size_t i=0;i<total;++i) {
        driver[i][0x51]=0xff;
        place(i,4.f,0.f,false);
    }
    wide.resize(total);
    const auto train=traffic(all,wide,lap,0);
    near(train.draft[0].host(),0,"Leader has no draft");
    for(size_t i=1;i<total;++i) {
        if(!(train.draft[i].host()>0.f && train.draft[i].host()<=1.f))throw std::runtime_error("Train draft");
        if(!wide.code[i*total+i-1] || !wide.code[(i-1)*total+i])throw std::runtime_error("Train neighbor code");
        if(train.driver[i].chain>total)throw std::runtime_error("Train chain length");
    }
    bool refused=false;
    wide.resize(total-1);
    try {traffic(all,wide,lap,0);} catch(const FormatError&) {refused=true;}
    near(refused,1,"Mismatched wide table refused");

    // The split table keeps the disc's six arrivals unless the race widens it.
    using namespace tt::timing;
    Split disc,field;
    field.capacity=int(total);
    std::array<SectorTime,total> sectors{};
    std::array<u32,total> last{};
    for(int i=0;i<int(total);++i) {
        disc.record(i,1,u32(1000+10*i),last[size_t(i)],sectors[size_t(i)]);
        field.record(i,1,u32(1000+10*i),last[size_t(i)],sectors[size_t(i)]);
    }
    near(disc.count,Split::disc_capacity,"Disc split capacity");
    near(field.count,double(total),"Wide split capacity");
    near(field.time[total-1],1120,"Last wide arrival");
    near(field.slot[total-1],double(total-1),"Last wide slot");
    std::array<int,total> places{};
    for(size_t i=0;i<total;++i)places[i]=int(i)+1;
    const auto posted=field.post(places);
    near(posted.count,double(total),"Wide split differences");
    near(posted.events[size_t(posted.count)-1].ms,120,"Last wide difference");
}

void test_driver() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes state(0x90c), params(0x1168), tune(0x6600), driver(0xf0);
    Input b{{state},{params},{driver},{tune},{}};
    write_le(tune,0x650c,.6f);
    write_le(tune,0x6510,.65f);
    write_le(tune,0x651c,1.f);
    write_le(tune,0x6520,.9f);
    write_le(state,0x55c,9.8f);
    write_le(state,0x59c,.8f);
    near(aim_bank(b,F(1)).request.host(),0,"Disable request in air");
    write_le(state,0x19c,500.f);
    near(aim_bank(b,F(1)).request.host(),.7425,"Interpolate bank gain");
    write_le(state,0x59c,3.f);
    near(aim_bank(b,F(1)).ratio.host(),2,"Limit yaw ratio");
    near(aim_bank(b,F(1)).request.host(),.585,"Lower gain at overshoot");
    near(aim_bank(b,F(-1)).request.host(),-.9,"Opposite direction bypass");
    const auto saturated=aim_bank(b,F(-2));
    near(saturated.request.host(),-1,"Limit stored bank demand");
    near(saturated.stick.host(),1.8,"Preserve raw handlebar demand");
    write_le(driver,0x34,1.f);
    write_le(state,0x468,.02f);
    driver[0x1e]=1;
    near(apply_driver(b).throttle.host(),.02,"Corner slew");
    driver[0x1e]=0;
    near(apply_driver(b).throttle.host(),1,"Straight throttle");
    near(apply_driver(b).flags&2,0,"No tuck at low speed");
    write_le(state,0x55c,24.f);
    near(apply_driver(b).flags&2,2,"Tuck at full speed");
    params[0x252]=7;
    driver[0x1e]=3;
    write_le(driver,0x28,12.f);
    near(suggestion(b).braking,1,"Cue during braking");
    near(suggestion(b).gear,1,"Scooter cue");
    write_le(driver,0x28,30.f);
    near(suggestion(b).gear,255,"No cue below target");
    write_le(params,0x26e,u16(8000));
    write_le(params,0x20c,u16(1000));
    write_le(state,0x51a,s16(8000));
    near(launch_throttle(b,12).throttle.host(),.625,"Start throttle before release");
    write_le(state,0x51a,s16(5000));
    near(launch_throttle(b,13).rising,1,"Low-rpm launch hysteresis");
}

void test_contact() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes state(0x90c), params(0x1168), tune(0x6400), driver(0xf0);
    Input b{{state},{params},{driver},{tune},{}};
    write_le(state,0x69e,s16(1));
    tune[0x39cb]=30;
    const auto next=recovery(b,true,2);
    near(next.flags,0,"Moving after recovery");
    near(next.ticks,-180,"Temporary exclusion");
    near(recovery(b,true,1).ticks,0,"Skip single-bike exclusion");
    write_le(state,0x69e,s16(-1));
    near(excluded(b),1,"Last excluded step");
    near(recovery(b,true,2).ticks,0,"Rejoin traffic");
    write_le(state,0x69e,s16(0x7fff));
    near(recovery(b,true,2).ticks,0x7fff,"Infinite hold");
    near(excluded(b),0,"Hold permits pairs");
    driver[0x1c]=4;
    near(excluded(b),1,"Excluded line");
    const auto hit=impact({},0,3,F(3750),false);
    near(hit.level.host(),.5,"Wall level");
    near(impact(hit,1,0,F(.25f),true).other,3,"Preserve first hit on tie");
    near(impact(hit,1,0,F(2),false).level.host(),1,"Saturate pair level");
    write_le(params,0x48,100.f);
    RaceLimits limits{10,5,2,1,0};
    near(penalty(b,limits,false,0,0,F(499)).ticks,0,"Impact under threshold");
    near(penalty(b,limits,false,0,0,F(500)).ticks,120,"Timed wall penalty");
    near(penalty(b,limits,false,0,5,F(500)).ticks,0,"Rear strike exemption");
    near(penalty(b,limits,true,0,5,F(500)).invalid,1,"Immediate wall failure");
    near(penalty(b,limits,true,2,0,F(0)).objects,1,"Count object in test");
    limits.seconds=255;
    near(penalty(b,limits,false,1,9,F(.5f)).flagged,1,"Flagged pair");
    ServiceContext service_rule{true,180000,1,0,F(2000),F(200),true,F(.5f)};
    near(service(b,service_rule).flags,0,"No service after time limit");
    --service_rule.time_thirds;
    near(service(b,service_rule).flags,4,"Service before time limit");
    state[0x486]=2;
    near(service(b,service_rule).flags,0,"Tire request gate");
    write_le(state,0x4e4,50.f);
    write_le(state,0x4e8,1000.f);
    write_le(state,0x4ec,1.f);
    near(service(b,service_rule).flags,12,"Fuel request remains possible");

    gt4r::course::Runway r{};
    r.min={-2,-2,-2};
    r.max={2,2,2};
    r.vertices={{{-1,-1,0}},{{1,-1,0}},{{0,1,0}}};
    r.triangles={{{0,1,2}}};
    r.clusters={{{0}}};
    const V3 above{F{},F{},F(6)},below{F{},F{},F(-1)};
    auto plane=segment(r,above,below);
    near(plane.triangle,0,"Segment reaches plane");
    near(plane.normal.z.host(),1,"Unit plane normal");
    near(plane.fraction.host(),2./3,"Clipped segment fraction");
    near(segment(r,below,above).triangle,-1,"Back face");
}

void test_meter() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes s(0x90c), p(0x1168);
    const Input b{{s},{p},{},{},{}};
    write_le(s,0x4a8,.75f);
    write_le(s,0x4ac,1.f);
    write_le(s,0xc4,.18f);
    write_le(s,0x1b8,.23f);
    write_le(s,0x5f4,u32(2019));
    write_le(p,0x10b4,.12359997f);
    write_le(s,0x5c4,-20.418917f);
    auto m=meter(b);
    near(m.front.host(),1,"Meter uses front brake command");
    near(m.rear.host(),1,"Linked rear brake");
    near(m.throttle.host(),0,"Throttle hidden in reverse");
    near(m.metres,2019,"Meter uses cumulative integer metres");
    s[0x111]=0xc1;
    s[0x205]=32;
    near(tire_level(b.state,0),-63,"Signed front tire temperature");
    near(tire_level(b.state,1),32,"Rear tire wear");
    near(m.air.host(),.14868152,"Air resistance");
    s[0x540]=1;
    s[0x6b8]=1;
    near(meter(b).throttle.host(),.75,"Throttle in gear");
    near(meter(b).rear.host(),0,"Separate rear brake release");
    write_le(s,0x6ac,.55f);
    near(meter(b).rear.host(),.55,"Separate rear brake");
    s[0x6b8]=0;
    near(meter(b).rear.host(),.55,"Rear request overrides linked brake");
    near(dial_sweep(299,9000,12000).ticks.host(),182.25f,"Before the first tick");
    const auto first=dial_sweep(300,9000,12000);
    near(first.face,12,"12k face");
    near(first.ticks.host(),186.75f,"Exactly on the first tick");
    near(first.limiter.host(),135,"Combination meter redline");
    near(first.center.host(),120,"Road meter redline");
    near(dial_sweep(0,12000,12001).face,16,"Above 12k");
    near(dial_sweep(0,12000,16000).face,16,"16k face");
    near(dial_sweep(0,16000,16001).face,20,"Above 16k");
    const auto at_red=bar_sweep(9000,9000);
    near(at_red.lit.host(),at_red.limiter.host(),"Bar at redline");
    near(bar_sweep(13000,9000).lit.host(),1,"Bar saturation");
    near(meter_speed(F(10.384395f),true),23,"Route 5 mph");
    near(meter_speed(F(10.384395f),false),37,"Route 5 km/h");
    near(meter_speed(F(20.1165f),true),45,"TT mph conversion near boundary");
    near(signal_opacity(39,false),1,"Three at 142 ticks left");
    near(signal_opacity(43,false),5./9,"Three at 138 ticks left");
    near(signal_opacity(48,false),0,"Countdown gap");
    near(signal_opacity(54,true),2./3,"Start fade at Route 5 step 234");
    near(signal_opacity(62,true),0,"Start hidden at Route 5 step 242");
}

void test_director() {
    using namespace gt3r;
    using tt::view::OnBoard;
    using tt::view::CourseCamera;
    gt4r::ProgramRandom global{0xfedcba98,true},expected=global;
    const u32 timer=0xff000000;
    const auto seed=OnBoard::session_seed(global,timer);
    near(seed,u32(expected.step()+timer),"Seed wraps with the timer");
    OnBoard mounted;
    mounted.reset(false,seed);
    near(mounted.random.s,seed,"No picture marks, no initial draw");
    auto stream=mounted.random;
    mounted.reset(true,seed);
    stream.step();
    near(mounted.random.s,stream.s,"Picture marks take one draw");
    for(bool replay:{false,true}) {
        if(OnBoard::opening(0,replay,0))throw std::runtime_error("No countdown");
        for(int hold:{120,480,600}) {
            const auto last=u32(replay?hold+60:hold-60);
            if(!OnBoard::opening(hold,replay,last) || OnBoard::opening(hold,replay,last+1))
                throw std::runtime_error("Last countdown frame");
        }
    }
    Bytes b(0x90c);
    CourseCamera tv;
    gt4r::race::ReplayScript script;
    auto recover=[&]{return tv.recovery(mounted,0,script,{b},{},0,100.f);};
    write_le(b,0x69e,u16(1));
    if(recover())throw std::runtime_error("Empty camera track");
    near(mounted.random.s,stream.s,"A missing shot returns its draw to the mount");
    script.lap_length=script.end=100;
    script.records.resize(2);
    for(int i=0;i<2;i++) {
        auto& shot=script.records[i];
        shot.start=50.f*i;
        shot.end=shot.start+50.f;
        shot.kind=4;
        shot.eye[2].keys={{0,10}};
        shot.lens.keys={{0,40}};
        shot.dissolve=.25f;
    }
    write_le(b,0x4c4,48.f);
    if(!recover() || !tv.cut())throw std::runtime_error("First recovery shot");
    near(tv.lens.host(),40,"Recovery lens");
    write_le(b,0x4c4,51.f);
    if(!recover() || tv.cut())throw std::runtime_error("Last clamped frame before cutting");
    if(!recover() || !tv.cut() || tv.record()!=&script.records.back())
        throw std::runtime_error("Cut to the next section");
    near(tv.cut_dissolve(),.25,"Outgoing dissolve");
    const auto last=mounted.random.s;
    write_le(b,0x69e,u16(-120));
    b[0x69d]=4;
    if(recover() || tv.record())throw std::runtime_error("Remount during crash latch");
    near(mounted.random.s,last,"No second draw on the remount tick");
    for(int i=0;i<120;i++)mounted.magnification(true);
    near(mounted.magnification(true).host(),4,"Held replay zoom");
    for(int i=0;i<120;i++)mounted.magnification(false);
    near(mounted.magnification(false).host(),1,"Released replay zoom");
}

void test_camera() {
    using namespace gt3r;
    const gt4r::course::Runway course{};
    const gt4r::sim::RoadGround road(course);
    Bytes b(0xa10), v(0x30), q(0x2c4), mounts(25*32);
    write_le(q,0x188,90.f);
    write_le(q,0x194,1.f);
    write_le(mounts,8,-.75f);
    auto camera=[&](u32 id,float look=0) {
        write_le(q,0x184,id);
        return tt::view::place({b},{v},{q},{mounts},road,look);
    };
    for(u32 id:{0,1,6,7,14,18,20,25}) {
        const auto at=(id==25?0:id)*32;
        write_le(mounts,at+24,1.f);
        for(u32 flag:{0,2}) {
            write_le(mounts,at+28,flag);
            const int expected=id==1 || id==20?2:id==0 || id==25?0:int(flag>>1);
            near(camera(id).sound_mode,expected,"CameraOnBoard gain selection");
        }
    }
    // Only the alternate form of the same mount adds 15 degrees of
    // steering rotation. Both views must still honor head movement.
    const auto front=camera(0), bars=camera(25);
    near(front.matrix.c[0].x.host(),1,"Steering should leave the forward view level");
    near(bars.matrix.c[0].x.host(),std::cos(std::numbers::pi/12),"Handlebar bank");
    near(bars.mount_offset.z.host(),-.75,"Alternate mount reuses the front anchor");
    write_le(q,0x2a0,25.f);
    for(u32 id:{0,25}) {
        q[0x295]=0;
        near(camera(id).look.host(),25,"Look to side");
        q[0x295]=1;
        near(camera(id).look.host(),205,"Look behind");
    }

    tt::view::FreeLook look{};
    look.step(.19f,0);
    near(look.yaw,0,"Free stick center");
    look.step(1,0);
    near(look.yaw,std::numbers::pi/2*(1-std::exp(-14./60)),"GT4R free look response");
    for(int i=0;i<100;++i)look.step(1,0);
    near(look.yaw,std::numbers::pi/2,"Look to the right");
    write_le(q,0x2a0,0.f);
    for(u32 id:{0,1,6,25}) {
        q[0x295]=0;
        const auto right=camera(id,look.yaw);
        near(right.matrix.c[0].x.host(),0,"Free look rotates the camera");
        near(right.look.host()/90,1,"Free look listener");
        q[0x295]=1;
        near(camera(id,look.yaw).look.host(),180,"Look back overrides the stick");
    }
    look.yaw=3.1f;
    look.step(-.01f,-1);
    if(look.yaw<=3.1f)throw std::runtime_error("Look across the rear by the short arc");
    for(int i=0;i<100;++i)look.step(0,0);
    near(look.yaw,0,"Free look returns to the front");
}

void test_controls() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes state(0x90c), params(0x1168), tune(0x6400), frame(0x20);
    Input b{{state},{params},{},{tune},{}};
    write_le(tune,0x2dd0,.1f);
    write_le(tune,0x2dd8,.25f);
    write_le(tune,0x2ddc,.125f);
    write_le(tune,0x2de0,.5f);
    write_le(tune,0x2de4,.25f);
    write_le(frame,4,s16(-500));
    write_le(frame,8,u16(1024));
    write_le(frame,0xa,u16(2048));
    write_le(frame,0xe,u16(512));
    frame[0]=31;
    const auto p=pedals(b,{frame});
    near(p.throttle.host(),.325,"Analog throttle response");
    near(p.brake.host(),.55,"Analog brake response");
    near(p.selected.host(),.125,"Rear axis overrides main brake");
    near(p.clutch.host(),1,"Clutch follows rear");
    near(gauges({frame}).steer,-12,"Negative gauge truncation");
    write_le(state,0x55c,-1.f);
    near(pedals(b,{frame}).selected.host(),.55,"Stepped reverse suppresses rear");
    state[0x6b8]=1;
    near(pedals(b,{frame}).selected.host(),0,"Independent brake");
    params[0x252]=7;
    near(pedals(b,{frame}).selected.host(),.125,"Scooter rear remains active");
    write_le(state,0x4a8,.125f);
    state[0x484]=3;
    write_le(frame,8,u16(0));
    frame[0]=0;
    near(pedals(b,{frame}).mode,3,"Digital release at exactly zero");
    frame[0]=10;
    near(pedals(b,{frame}).mode,1,"Analog release at exactly zero");
    state[0x69c]=1;
    state[0x144]=1;
    write_le(state,0x55c,16.f);
    write_le(state,0x1a4,1.f);
    write_le(params,0x45c,1.f);
    write_le(tune,0x329c,.25f);
    write_le(tune,0x32a0,.75f);
    write_le(frame,8,u16(4096));
    frame[7]=14;
    near(rider_flags(b,{frame},false),0x5a,"Automatic tuck and manual weight");
    near(rider_flags(b,{frame},true),0x42,"Inhibit weight controls");
    state[0x69d]=0x5b;
    state[0x486]=1;
    near(rider_flags(b,{frame},false),3,"Alternate driver");
    state[0x144]=0;
    near(auto_tuck(b,false,true),0x5b,"Airborne rider preserves tuck");
}

void test_trip() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes state(0x90c),params(0x1168),tune(0x6400);
    Input bike{{state},{params},{},{tune},{}};
    write_le(state,0x3c,1.f);
    write_le(state,0x468,.25f);
    write_le(state,0x564,-7.f);
    write_le(state,0x5ec,9.f);
    write_le(state,0x5f0,.5f);
    write_le(state,0x5f4,17u);
    write_le(state,0x68c,2.f);
    state[0x486]=1;
    tune[0x3934]=1;
    for(auto off:{0x2ea4,0x2eb4,0x36a8})write_le(tune,off,1000.f);
    const auto back=speeds(bike);
    near(back.distance.host(),9,"Reverse travel leaves the trip alone");
    near(back.fraction.host(),.5,"Reverse preserves the partial metre");
    near(back.metres,17,"Reverse odometer");
    near(back.mode_distance.host(),2,"Reverse automatic distance");
    for(auto wear:back.wear)near(wear.host(),1.75,"Reverse still counts toward wear");
    state[0x608]=1;
    write_le(state,0x564,7.f);
    const auto forward=speeds(bike);
    near(forward.distance.host(),10.75,"Forward trip with wear disabled");
    near(forward.fraction.host(),.25,"Forward remainder");
    near(forward.metres,19,"Whole metres including carry");
    near(forward.mode_distance.host(),3.75,"Automatic distance included");
    for(auto wear:forward.wear)near(wear.host(),0,"Condition guard");
}

void test_motion() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes state(0x910), params(0x1168), tune(0x6400), direct(0x220), hit(0xf0);
    Input bike{{state},{params},{hit},{tune},{direct}};
    constexpr u32 w=0x60;
    auto set = [&](u32 off,float v){write_le(state,off,v);};
    write_le(params,0x104c,.9f);
    write_le(params,0x1138,1.f);
    write_le(tune,0x327c,u32(1));
    set(0x488,.1f);
    set(0x58c,.6f);
    set(0x6a8,.8f);
    near(projection(bike).host(), .72, "Steer with bank");
    set(0x488,-.1f);
    near(projection(bike).host(), 1.26, "Countersteer");
    near(weight_position(F(-.5f)).host(), .75, "Rider shift direction");
    set(0x468,1.f/60);
    set(0x678,.1f);
    set(0x67c,1.f);
    set(0x5a4,20);
    state[0x69d]=4;
    write_le(tune,0x2d1c,u32(1));
    near(balance(bike).follower.host(),.1,"Fall retains follower");
    near(balance(bike).rate.host(),4*3.1415925,"Roll rate cap");
    write_le(tune,0x2d1c,u32(0));
    set(0x58c,1.2f);
    near(balance(bike).rate.host(),0,"Optional stop");
    near(balance(bike).angle.host(),std::numbers::pi/3,"Absolute roll stop");
    state[0x69d]=0;
    set(0x55c,3);
    set(w+0x2c,0);
    near(drift(bike,0).fade.host(),1,"Full-speed drift");
    set(w+0x20,12);
    set(w+0x28,9);
    near(slip(bike,0).ratio.host(),-.25,"Driving slip");
    set(w+0x20,-12);
    set(w+0x28,-9);
    near(slip(bike,0).ratio.host(),-.25,"Driving in reverse");
    set(w+0x20,0);
    near(slip(bike,0).ratio.host(),1,"Locked wheel");
    params[0x454+0x1d8]=1;
    write_le(params,0x100c,.05f);
    near(slip(bike,0).ratio.host(),-.45,"Velocity branch at zero rim speed");
    set(w+0x60,0);
    set(0x450,-30);
    near(lateral(bike,0).camber.host(),-30,"Zero fade retains camber");
    write_le(params,0x105c,300.f);
    set(w+0x64,.8f);
    near(brake(bike,0).torque.host(),240,"Brake pressure");
    if (brake(bike,0).flags!=3) throw std::runtime_error("Braking in air");
    state[0x69d]=0x20;
    near(terrain(bike).travel[0].host(),3,"Terrain override");
    state[0x69d]=0;
    near(terrain(bike).cosine[1].host(),.5,"Terrain cosine minimum");
    tune[0x3969]=1;
    constexpr u32 a=0x314;
    for (u32 offset:{0x18u,0x28u}) {
        write_le(params,a+offset,.25f);
        write_le(params,a+offset+4,40.f);
        write_le(params,a+offset+8,.75f);
        write_le(params,a+offset+12,80.f);
    }
    near(damper(bike,0,F(-.5f)).host(),60,"Compression between knees");
    near(damper(bike,0,F(.125f)).host(),-20,"Low rebound");
    near(damper(bike,0,F(1.f)).host(),-80,"High rebound");
    write_le(params,a+4,-1.f);
    write_le(params,a+8,1.f);
    write_le(params,a+0x40,10.f);
    write_le(params,a+0x44,98.f);
    set(0x468,.125f);
    set(0x46c,8);
    set(0x430,2);
    set(w+0x48,98);
    auto lifted=suspension(bike,0);
    if (!lifted.free || lifted.transition!=3) throw std::runtime_error("Lift event");
    near(lifted.speed.host(),.125,"Addition in unloaded wheel speed");
    set(0x430,-.0625f);
    set(w+0x48,0);
    auto landing=suspension(bike,0);
    if (landing.free || landing.transition!=2) throw std::runtime_error("Landing event");
    near(landing.load.host(),158,"Contact with damper load");
    const auto level=axes({}, {}, {});
    near(level[0][1].host(),1,"Zero yaw points along second axis");
    near(level[2][2].host(),1,"Level bike");
    set(0x2c,.11f);
    write_le(tune,0x2d1c,u32(1));
    write_le(tune,0x333c,u16(72));
    if (road_probe(bike).flags!=0x24 || road_probe(bike).timer!=72)
        throw std::runtime_error("Unloaded fall threshold");
    set(w+0x48,170);
    if (road_probe(bike).flags) throw std::runtime_error("Loaded bike fell too soon");
    state[0x69d]=0x24;
    set(0x2c,.5);
    if (road_probe(bike).flags!=0x24) throw std::runtime_error("Fall hysteresis equality");
    set(0x2c,.51f);
    if (road_probe(bike).flags!=4) throw std::runtime_error("Two-point contact recovery");
    set(0x588,0);
    set(0x58c,0);
    set(0x590,6.3f);
    set(0x82c,6.25f);
    const auto display=pose(bike);
    near((display.angle[2]-display.previous[2]).host(),.05,"Short interpolation after wrap");
    write_le(params,0x140,u16(2));
    wr32(params,0x144,0x160);
    wr32(params,0x148,0x170);
    write_le(params,0x164,2.f);
    write_le(params,0x174,3.f);
    near(curve({params},0x140,F(1)).host(),1.5,"Curve interior");
    near(curve({params},0x140,F(3)).host(),3,"Curve high end");
    wr32(params,0x148,0xfffffffcu);
    try {
        (void)curve({params},0x140,F(1));
        throw std::runtime_error("Invalid curve pointer accepted");
    } catch (const FormatError&) {}
}

void test_powertrain() {
    using namespace gt3r;
    using namespace tt::motion;
    Bytes state(0x90c), params(0x1168), tune(0x10000), direct(0x220), hit(0xf0);
    Input bike{{state},{params},{hit},{tune},{direct}};
    auto set = [&](u32 off,float v){write_le(state,off,v);};
    auto p = [&](u32 off,float v){write_le(params,off,v);};
    params[0x242]=2;
    params[0x243]=params[0x251]=1;
    p(0x284,8);
    p(0x288,.25f);
    p(0x2d0,.25f);
    p(0x2d4,.5f);
    p(0x2f4,1);
    set(0x468,.125f);
    set(0x550,8);
    set(0x538,.5f);
    state[0x540]=1;
    state[0x542]=1;
    write_le(params,0x20c,u16(10000));
    near(engine_speed(bike).engine.omega.host(),64,"Rear wheel locked to engine");
    near(rim_speed(bike,1).host(),4,"Driven rim");
    const auto w=wheel_offset(0);
    set(w+0x20,1);
    set(w+0x78,10);
    set(w+0x80,8);
    near(wheel_torque(bike,0).host(),-12,"Brake opposes positive motion");
    set(w+0x84,-12);
    near(rim_speed(bike,0).host(),0,"Braking cannot reverse free wheel");
    set(w+0x20,-1);
    near(wheel_torque(bike,0).host(),8,"Brake opposes reverse");
    params[0x252]=7;
    near(engine_speed(bike).engine.omega.host(),32,"Locked CVT uses current factor");
    p(0x2c4,-.5f);
    p(0x2a0,3);
    p(0x2a4,1);
    p(0x29c,2);
    near(cvt(bike,F(10),F(-2)).host(),.4375,"Negative torque adds no load to CVT");
    near(cvt(bike,F(10),F(1)).host(),.6875,"Positive torque raises ratio");
    near(cvt(bike,F(10),F(3)).host(),1,"CVT upper stop");
    p(0x2cc,1);
    near(cvt(bike,F(10),F(0)).host(),.25,"CVT lower stop");
    set(0x55c,-1);
    if (scooter_gear(bike)!=0) throw std::runtime_error("Reverse on coast");
    set(0x4b4,.1f);
    if (scooter_gear(bike)!=1) throw std::runtime_error("Forward under power");
    state[0x482]=1;
    if (scooter_gear(bike)!=0) throw std::runtime_error("Reverse request priority");
    state[0x4da]=1;
    if (scooter_gear(bike)!=1) throw std::runtime_error("Hold takes priority");
    state[0x4da]=0;
    set(0x55c,0);
    set(0x6ac,1);
    auto stopped=move(bike,false);
    if (!stopped.stopped || !(stopped.flags&1)) throw std::runtime_error("Secondary brake hold");
    if (move(bike,true).flags&1) throw std::runtime_error("Airborne should bypass low-speed latch");
    state[0x69d]=1;
    set(0x55c,.4f);
    if (!(move(bike,false).flags&1)) throw std::runtime_error("Low-speed hysteresis");
    set(0x55c,1);
    if (move(bike,false).flags&1) throw std::runtime_error("Release low-speed latch");
}

void test() {
    near(tt::level_value(-20, 16, 10, 1), -20, "Low preload");
    near(tt::level_value(-20, 16, 10, 6), 0, "Default preload");
    near(tt::level_value(-20, 16, 10, 10), 16, "High preload");
    near(tt::level_value(29, 53, 10, 4), 37, "Interpolated spring");
    near(tt::level_value(29, 53, 10, 2), 31, "Truncate before adding");
    near(tt::level_value(67, 67, 1, 1), 67, "Fixed spring");
    try {
        (void)tt::level_value(10, 20, 10, 0);
        throw std::runtime_error("Accepted level below range");
    } catch (const gt4r::FormatError&) {}
    tt::BikeParameters params;
    params.table(0x140, 4, 0x14c, 0x1ac);
    const auto moved = params.relocated(0x120000);
    if (params.h(0x140) != 4 || gt3r::rd32(moved, 0x144) != 0x12014c ||
        gt3r::rd32(moved, 0x148) != 0x1201ac || gt3r::rd32(params.bytes, 0x144) != 0x14c)
        throw std::runtime_error("Invalid table relocation");
    try {
        (void)params.f(0x14c);
        throw std::runtime_error("Unassigned value silently read");
    } catch (const gt4r::FormatError&) {}

    const double angle = std::numbers::pi / 4, c = std::sqrt(0.5);
    tt::BikeRig bike{};
    bike.front_axle = {0, 0, -1};
    bike.rear_axle = {0, 0, 1};
    bike.front_radius = bike.rear_radius = 0.3f;
    bike.pegs = {tt::Vec3{-0.2f, 0.1f, 0}, tt::Vec3{0.2f, 0.1f, 0}};
    const auto thin = tt::support_plane(bike, angle, 0, 0);
    const auto round = tt::support_plane(bike, angle, 0.05, 0.05);
    near(tt::peg_clearance(bike, thin), 0.2 * c, "Thin wheel clearance");
    near(tt::peg_clearance(bike, round), 0.2 * c + 0.05 * (1 - c), "Round tire lift");
    near(thin.clearance(bike.pegs[0]), tt::support_plane(bike, -angle, 0, 0).clearance(bike.pegs[1]),
         "Mirrored lean");

    bike.rear_radius = 0.34f;
    bike.rear_axle.y = 0.1f;
    const auto tilted = tt::support_plane(bike, angle, 0.06, 0.09);
    near(std::hypot(tilted.x, tilted.y, tilted.z), 1, "Unit normal");
    near(tilted.clearance(bike.front_axle), 0.24 * c + 0.06, "Front contact");
    near(tilted.clearance(bike.rear_axle), 0.25 * c + 0.09, "Rear contact");
    const auto upright = tt::support_plane(bike, 0, 0.06, 0.09);
    near(upright.clearance(bike.front_axle), 0.3, "Upright front");
    near(upright.clearance(bike.rear_axle), 0.34, "Upright rear");
    try {
        (void)tt::support_plane(bike, angle, 0.4, 0);
        throw std::runtime_error("Impossible tire accepted");
    } catch (const gt4r::FormatError&) {}

    const tt::RollingGear gear{5, 0.25};
    near(gear.speed_kmh(300), 1.8 * std::numbers::pi, "One wheel revolution per second");
    near(gear.thrust_n(10), 200, "Wheel force");
    near(gear.speed_kmh(300) / 3.6 * gear.thrust_n(10), 10 * 300 * 2 * std::numbers::pi / 60, "Power");
}
} // namespace

int main() {
    try {
        test();
        test_controls();
        test_camera();
        test_director();
        test_meter();
        test_contact();
        test_input();
        test_timing();
        test_wide_field();
        test_driver();
        test_motion();
        test_trip();
        test_powertrain();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}

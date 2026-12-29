#include "tt/bike_traffic.h"

namespace tt::motion {
namespace rules=gt4r::sim::rules;
namespace ex=gt3r::sim::exact;

// 2E4D58. Negative post-recovery time makes the bike invisible
// to the proximity and vehicle collision tests.
bool excluded(const Input& b) {
    return b.state.byte(0x461) || b.state.half(0x69e)<0 || b.hit.byte(0x1c)==4;
}

// What 3A17F8 reads of one motorcycle and its driver.
static void observe(const Input& b,ex::Car& c,rules::NearExtra& x) {
    const Record s=b.state,p=b.params,h=b.hit;
    if (p.byte(0x30)!=1) throw gt3r::FormatError("Expected TT motorcycle");
    c.index=s.byte(0x460);
    c.ghost=excluded(b);
    c.x535=s.byte(0x4d1);
    c.p.body_front=p(0);
    c.p.body_rear=p(4);
    c.p.body_width=p(8);
    c.p.body_height=p(12);
    c.pos={s(0),s(4),s(8)};
    c.fwd={s(12),s(16),s(20)};
    c.lat={s(24),s(28),s(32)};
    c.f3e4=s(0x4c4);
    c.speed=s(0x55c);
    x.driver_line=h.byte(0x1c);
    x.follow=h.byte(0x51);
    x.course_rate=s(0x66c);
}

Traffic traffic(std::span<const Input> bikes,Pairs pairs,F lap,u8 rule) {
    const auto n=bikes.size();
    if (n>Pairs::kCars) throw gt3r::FormatError("Too many TT traffic slots");
    Traffic result{};
    result.pairs=pairs;
    std::array<ex::Car,Pairs::kCars> cars{};
    std::array<rules::NearCar,Pairs::kCars> view{};
    for (size_t i=0;i<n;++i) {
        view[i]={&cars[i],&result.driver[i]};
        observe(bikes[i],cars[i],result.driver[i]);
    }
    // 3A17F8 follows Online's pair rules, including the distant release.
    rules::proximity(std::span(view).first(n),result.pairs,lap,rule,false,true);
    for (size_t i=0;i<n;++i) {
        auto& x=result.driver[i];
        // 435DE0 returns immediately for type 1, before any car-zone
        // tests. Those cells and the two side gaps are write-only in
        // GT4's pair pass, so restore the 435D88 values here.
        x.zone={};
        x.gap_left=x.gap_right=F(1000);
        result.draft[i]=cars[i].slip_target;
    }
    return result;
}

// The same pass as rules::proximity for the US Online branch, whose
// tables stop at six cars. Keep its order of operations for every pair.
WideTraffic traffic(std::span<const Input> bikes,WidePairs& pairs,F lap,u8 rule) {
    const auto n=bikes.size();
    if (n>size_t(kFieldSeats) || pairs.count!=n) throw gt3r::FormatError("Invalid TT traffic field");
    WideTraffic result;
    result.driver.resize(n);
    result.draft.resize(n);
    std::vector<ex::Car> cars(n);
    for (size_t i=0;i<n;++i) observe(bikes[i],cars[i],result.driver[i]);
    auto& driver=result.driver;
    for (auto& x:driver) x.chain=0;
    for (auto& x:driver) rules::near_reset(x);
    const auto slip=[&](size_t i,size_t j)->F& {return pairs.slip[i*n+j];};
    const auto code=[&](size_t i,size_t j)->u8& {return pairs.code[i*n+j];};
    for (size_t i=0;i<n;++i)
        for (size_t j=i+1;j<n;++j) {
            const auto &a=cars[i],&b=cars[j];
            auto &xa=driver[i],&xb=driver[j];
            rules::PairView pv;
            if (!rules::pair_view(a,xa,b,xb,pv)) {
                slip(i,j)=F{}; slip(j,i)=F{};
                code(i,j)=0; code(j,i)=0;
                rules::let_go(xa,b);
                rules::let_go(xb,a);
                continue;
            }
            const F w=(a.p.body_width+b.p.body_width)*F(.5f);
            const F ab=a.p.body_front+b.p.body_rear,ba=a.p.body_rear+b.p.body_front;
            rules::zones(xa,pv.dist,pv.u_a,pv.v_a,ab,ba,w);
            rules::zones(xb,pv.dist,pv.u_b,pv.v_b,ba,ab,w);
            code(i,j)=rules::position_code(pv.dist,pv.u_a,pv.v_a,ab,ba,w);
            code(j,i)=rules::position_code(pv.dist,pv.u_b,pv.v_b,ba,ab,w);
            if (rule==6) {
                rules::let_go(xa,b);
                rules::let_go(xb,a);
            } else {
                F gap,rate;
                if (rules::closing(a,xa,b,xb,lap,pv.v_a,gap,rate)) rules::contact(xa,b,gap,rate);
                else rules::let_go(xa,b);
                if (rules::closing(b,xb,a,xa,lap,pv.v_b,gap,rate)) rules::contact(xb,a,gap,rate);
                else rules::let_go(xb,a);
            }
            slip(i,j)=rules::slipstream(b,pv.u_b,pv.v_b);
            slip(j,i)=rules::slipstream(a,pv.u_a,pv.v_a);
        }
    for (size_t i=0;i<n;++i) {
        F sum{};
        for (size_t j=0;j<n;++j) sum=sum+slip(i,j);
        if (F(1.f)<sum) sum=F(1.f);
        result.draft[i]=sum;
    }
    for (size_t i=0;i<n;++i) {
        u8 length=0;
        int k=int(i);
        for (size_t steps=0;steps<n;++steps) {
            k=k>=0 && size_t(k)<n?int(gt3r::s8(driver[size_t(k)].follow)):-1;
            if (k==-1) break;
            ++length;
        }
        driver[i].chain=length;
    }
    for (auto& x:driver) {
        // 435DE0, as above: no car-zone cells for a motorcycle.
        x.zone={};
        x.gap_left=x.gap_right=F(1000);
    }
    return result;
}

// 39F9C0. No production bike opts in. Useful for testing inherited
// car branches separately from the motorcycle suspension and rider.
MovingPart speed_part(const Input& b) {
    const Record s=b.state,p=b.params;
    ex::Car c{};
    c.speed=s(0x55c);
    c.a_y=s(0x574);
    c.brake_pedal=s(0x4ac);
    c.dt=s(0x468);
    rules::NearExtra x{};
    x.speed_lo=p(0x10c4);
    x.speed_hi=p(0x10c8);
    x.speed_rate=p(0x10cc);
    x.speed_state=s.byte(0x5b2);
    x.speed_state2=s.byte(0x5b3);
    x.speed_part_state2=s(0x5b8);
    F position=s(0x5b4);
    rules::speed_part(c,x,p.byte(0x10c3),position);
    return {x.speed_state,x.speed_state2,position,x.speed_part_state2};
}
} // namespace tt::motion

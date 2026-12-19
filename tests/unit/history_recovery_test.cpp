#include "history_recovery.hpp"
#include <cmath>
#include <iostream>
#include <limits>
using namespace harness::observation;
namespace {
void check(bool value) { require(value,"automatic history recovery regression"); }
template<class F> void rejects(F f) { bool rejected=false; try { f(); } catch (...) { rejected=true; } check(rejected); }
Json arm() { return {{"joint_order",{"a","b"}},{"lower",{-1.,-1.}},{"upper",{1.,1.}},
  {"velocity",{1.,1.}},{"acceleration",{2.,2.}},{"start_tolerance",.01},{"goal_tolerance",.01}}; }
Json state(Ns t,double q) { return {{"epoch",1},{"t_ns",t},{"arm_positions",{q,-q}}}; }
void fill(RecoveryMotionHistory &h) {
  h.configure(arm());
  for (Ns i=0;i<=120;++i) h.observe(state(i*50000000LL,static_cast<double>(i)*.0015),1,i*50000000LL);
}
}
int main() {
  try {
    RecoveryMotionHistory h; fill(h);
    check(h.ready(1,6000000000LL) && h.freeze(1,6000000000LL));
    auto retreat=h.trajectory(Json::array({.18,-.18}),false,.25,.25,30);
    auto align=h.trajectory(Json::array({.03,-.03}),true,.25,.25,30);
    check(retreat.at("joint_order")==arm().at("joint_order"));
    check(std::abs(retreat.at("points").back().at("positions")[0].get<double>()-.03)<1e-10);
    check(std::abs(align.at("points").back().at("positions")[0].get<double>()-.045)<1e-10);
    double previous=-1;
    for (const auto &point:retreat.at("points")) {
      const double t=point.at("time_s"); check(t>previous); previous=t;
      for (const auto &v:point.at("velocities")) check(std::abs(v.get<double>())<=.250001);
      for (const auto &a:point.at("accelerations")) check(std::abs(a.get<double>())<=.500001);
    }
    // Continued observations during the hold must not move the trigger anchor.
    for (Ns i=121;i<=200;++i) h.observe(state(i*50000000LL,.18),1,i*50000000LL);
    check(h.receipt().at("reference_ns")==6000000000LL);
    check(h.trajectory(Json::array({.18,-.18}),false,.25,.25,30)==retreat);
    rejects([&] { h.trajectory(Json::array({.8,-.8}),false,.25,.25,30); });
    rejects([&] { h.trajectory(Json::array({.18,-.18}),false,.25,.25,.01); });
    // Out-of-order/changed samples, incomplete coverage and clock resets fail.
    h.observe(state(10000000000LL,.5),1,10000000000LL);check(!h.ready(1,10000000000LL));
    fill(h);check(!h.ready(1,6200000000LL));
    h.observe(state(6300000000LL,.18),1,6300000000LL);check(!h.ready(1,6300000000LL));
    fill(h);check(h.freeze(1,6000000000LL));
    auto changed=state(6000000000LL,.18);changed["epoch"]=2;h.observe(changed,2,6000000000LL);
    rejects([&] { h.trajectory(Json::array({.18,-.18}),false,.25,.25,30); });
    fill(h);auto bad=state(6050000000LL,.18);bad["arm_positions"][0]=std::numeric_limits<double>::quiet_NaN();
    h.observe(bad,1,6050000000LL);check(!h.ready(1,6050000000LL));
    // A faster observed approach can be replayed at lower recovery limits;
    // the continuity threshold never increases output velocity/acceleration.
    RecoveryMotionHistory slower;auto limited=arm();limited["velocity"]={.1,.1};limited["acceleration"]={.2,.2};
    slower.configure(limited,1,.25,10);
    for (Ns i=0;i<=30;++i) slower.observe(state(i*50000000LL,static_cast<double>(i)*.015),1,i*50000000LL);
    check(slower.freeze(1,1500000000LL));
    const auto retimed=slower.trajectory(Json::array({.45,-.45}),false,1,1,30);
    check(retimed.at("points").back().at("time_s").get<double>()>1);
    for (const auto &point:retimed.at("points")) {
      for (const auto &v:point.at("velocities")) check(std::abs(v.get<double>())<=.100001);
      for (const auto &a:point.at("accelerations")) check(std::abs(a.get<double>())<=.200001);
    }
    // A stationary pause must not erase the earlier approach. The selected
    // checkpoint and every intermediate point stay inside the trigger envelope.
    RecoveryMotionHistory recent;recent.configure(arm(),5,.25,10);
    for (Ns i=0;i<=120;++i) recent.observe(state(i*50000000LL,std::min(.9,static_cast<double>(i)*.01)),1,i*50000000LL);
    check(recent.freeze(1,6000000000LL,.25));
    const auto bounded=recent.trajectory(Json::array({.9,-.9}),false,.25,.25,30);
    check(bounded.at("points").back().at("positions")[0].get<double>()<.8);
    for(const auto &point:bounded.at("points"))
      check(std::abs(point.at("positions")[0].get<double>()-.9)<=.250001);
    RecoveryMotionHistory stationary;stationary.configure(arm(),5,.25,10);
    for(Ns i=0;i<=120;++i) stationary.observe(state(i*50000000LL,0),1,i*50000000LL);
    check(!stationary.freeze(1,6000000000LL,.25));
    std::cout<<"automatic history targets, timing, limits, anchor and rejection checks passed\n";
    return 0;
  } catch(const std::exception &error) { std::cerr<<error.what()<<'\n';return 1; }
}

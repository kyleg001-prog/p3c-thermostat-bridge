#pragma once
#include "ControlPlan.h"
#include <atomic>

namespace bus {
// Owned by the Zigbee task or the main loop holding the Zigbee lock.
// The bus task may invalidate the slot asynchronously, never populate it.
struct LatestTarget {
  static constexpr uint32_t lifetime=20000;
  enum State { Closed, Accepting, Pending };
  std::atomic<int> state{Closed};
  std::atomic<unsigned> held{0},replaced{0},advanced{0},cancelled{0};
  ControlRequest next{};
  Preview expected{};
  uint32_t since=0;
  static bool temperature(ControlRequest r) {
    return r.cluster==0x201 && (r.attribute==0x11 || r.attribute==0x12);
  }
  static bool same(Preview a,Preview b) {
    return a.ok && b.ok && a.heat==b.heat && a.cool==b.cool && a.mode==b.mode && a.fan==b.fan;
  }
  void cancel() {
    if(state.exchange(Closed)==Pending)++cancelled;
  }
  void begin(Preview base,Policy p,ControlRequest r) {
    cancel();
    if(!temperature(r))return;
    expected=project(base,p,r.cluster,r.attribute,r.value);
    if(expected.ok && !same(expected,base))state=Accepting;
  }
  bool offer(Policy p,ControlRequest r,uint32_t now) {
    int prior=state.load();
    if(prior==Closed || !temperature(r) ||
       !project(expected,p,r.cluster,r.attribute,r.value).ok)return false;
    next=r;since=now;
    if(!state.compare_exchange_strong(prior,Pending))return false;
    ++held;
    if(prior==Pending)++replaced;
    return true;
  }
  void expire(uint32_t now) {
    int prior=Pending;
    if(state==Pending && now-since>=lifetime && state.compare_exchange_strong(prior,Accepting))
      ++cancelled;
  }
  bool pull(uint32_t now,ControlRequest &out) {
    if(state.exchange(Closed)!=Pending)return false;
    // A radio callback can run a few ticks after this iteration sampled now.
    if(int32_t(now-since)<0)since=now;
    if(now-since>=lifetime){++cancelled;return false;}
    out=next;
    return true;
  }
  bool consume(Preview actual,Policy p,uint32_t now,ControlRequest &out) {
    if(!pull(now,out))return false;
    auto goal=project(actual,p,out.cluster,out.attribute,out.value);
    if(!same(expected,actual) || !goal.ok || same(goal,actual)) {
      ++cancelled;return false;
    }
    return true;
  }
};
inline LatestTarget latest;
}

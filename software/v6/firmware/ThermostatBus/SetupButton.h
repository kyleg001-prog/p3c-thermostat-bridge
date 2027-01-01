#pragma once
#include <stdint.h>

namespace p3c {
constexpr int setupPin=9; // TP5 BOOT, R3 pull-up. Never drive this GPIO.
struct SetupButton {
  // GPIO9 is also the boot strap. Require a clean release after startup,
  // a new 3-20 second hold and a full second high before requesting reset.
  static constexpr uint32_t minHoldMs=3000u, maxHoldMs=20000u;
  enum State { Startup, WaitHigh, Released, Timing, Confirm } state=Startup;
  static constexpr uint32_t bounceMs=120u, maxGapsMs=350u;
  uint32_t since=0, previous=0, releasedAt=0, gaps=0, lastHold=0, bounces=0;
  void start(uint32_t now){state=Timing;since=now;gaps=0;}
  bool update(uint32_t now,bool low) {
    if(state==Startup && now<15000u)return false;
    if(state==Startup || now-previous>300u){state=WaitHigh;since=now;}
    previous=now;
    if(state==WaitHigh){
      if(low)since=now;
      else if(now-since>=1000u)state=Released;
    } else if(state==Released && low){
      start(now);
    } else if(state==Timing){
      if(now-since>maxHoldMs){state=WaitHigh;since=now;}
      else if(!low){
        lastHold=now-since-gaps;
        releasedAt=now;state=Confirm;
      }
    } else if(state==Confirm){
      const uint32_t gap=now-releasedAt;
      if(low){
        // Exclude short contact gaps from the three seconds. Never splice
        // separate presses or count a train of glitches as a long press.
        if(gap<=bounceMs && gaps+gap<=maxGapsMs){
          gaps+=gap;++bounces;state=Timing;
        } else start(now);
      } else if(gap>=1000u){
        state=Released;
        return lastHold>=minHoldMs;
      }
    }
    return false;
  }
};

struct PairingControl {
  SetupButton button;
  bool pending=false;
  uint32_t since=0;
  void sample(uint32_t now,bool low) {
    if(pending && (low || now-since>=60000u))pending=false;
    if(button.update(now,low)){pending=true;since=now;}
  }
  template<class B,class M>
  bool due(const B& b,const M& m,uint32_t quiet,bool uartIdle) const {
    return pending && uartIdle && quiet>=80 && !m.partial() && !b.installing &&
      !b.gap.discovery && !b.busy() && !b.pending && !b.answer.n && !b.tx.rows;
  }
};
}
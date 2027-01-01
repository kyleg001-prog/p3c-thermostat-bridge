#pragma once
#include "BusWindow.h"
namespace bus {
// Routine polls only. Count elapsed loop time against the first unmet condition.
// No frame contents are retained. Never use diagnostics to authorize a read.
struct PollTrace {
  enum { Priority=BusWindow::GateCount, Other, Count };
  struct Delay {
    uint32_t ms[Count]{};
    unsigned primary() const {
      unsigned best=0;
      for(unsigned k=1;k<Count;++k)if(ms[k]>ms[best])best=k;
      return best;
    }
  } wait;
  struct Record {
    Delay delay;
    uint32_t at,interval;
    int age;
    unsigned row;
    bool catchup;
  } recent[2]{};
  uint32_t stamp=0,lastPair=0,maxPair=0;
  bool earlyOpening=false;
  unsigned openings=0,lateOpenings=0,lateExchange=0,lateFeedback=0;
  bool recentOpening[2]{};
  unsigned reason=0,total=0,early=0,latePairs=0;
  // From the final discard to fresh local write evidence. Poll dispatch
  // and hub delivery are separate events. Count interruptions separately.
  bool rebuilding=false;
  unsigned restored=0,interrupted=0,crcRestored=0;
  uint32_t lastRestore=0,maxRestore=0;
  void interrupt(){
    if(rebuilding)++interrupted;
    rebuilding=false;
  }
  void restoredProof(uint32_t elapsed,bool crcLoss){
    if(!rebuilding)return;
    rebuilding=false;
    ++restored;
    if(crcLoss)++crcRestored;
    lastRestore=elapsed;
    if(elapsed>maxRestore)maxRestore=elapsed;
  }
  void sample(uint32_t now,unsigned gate){
    if(reason)wait.ms[reason]+=now-stamp;
    stamp=now;reason=gate;
  }
  void reset(){reason=0;wait={};earlyOpening=false;}
  void dispatched(uint32_t now,uint16_t reg,uint32_t interval,int age,bool caught){
    sample(now,0);
    recentOpening[total%2]=earlyOpening;
    if(earlyOpening)++openings;
    recent[total%2]={wait,now,interval,age,reg,caught};
    ++total;
    if(caught)++early;
    reset();
  }
  void pairInterval(uint32_t interval){
    lastPair=interval;
    if(interval>maxPair)maxPair=interval;
    if(interval<25000)return;
    ++latePairs;
    if(total<2 || recent[(total-1)%2].row!=0x3b03 || recent[total%2].row!=0x3b02)return;
    if(recentOpening[0] || recentOpening[1])++lateOpenings;
    Delay combined{};
    for(unsigned k=1;k<Count;++k)
      combined.ms[k]=recent[0].delay.ms[k]+recent[1].delay.ms[k];
    if(combined.primary()==BusWindow::Exchange)++lateExchange;
    if(combined.primary()==BusWindow::Feedback)++lateFeedback;
  }
  template<class Output> void print(Output &o) const {
    o.printf("rx_rebuilding=%u rx_restored=%u rx_interrupted=%u rx_crc_restored=%u rx_restore_ms=%u rx_max_ms=%u\n",
      unsigned(rebuilding),restored,interrupted,crcRestored,unsigned(lastRestore),unsigned(maxRestore));
    o.printf("early_openings=%u late_openings=%u late_exchange=%u late_feedback=%u\n",
      openings,lateOpenings,lateExchange,lateFeedback);
    o.printf("poll_count=%u catchups=%u pair_ms=%u pair_max_ms=%u pair_late=%u poll_gate=%u\n",
      total,early,unsigned(lastPair),unsigned(maxPair),latePairs,reason);
    for(unsigned i=0;i<2 && i<total;++i){
      const auto &r=recent[(total-1-i)%2];
      const auto &m=r.delay.ms;
      o.printf("poll #%u at_ms:%u row:%04X gap_ms:%u age_ms:%d catchup:%u gate:%u hold:%u demand:%u feedback:%u exchange:%u quiet:%u priority:%u other:%u\n",
        total-i,unsigned(r.at),r.row,unsigned(r.interval),r.age,unsigned(r.catchup),r.delay.primary(),
        unsigned(m[BusWindow::Hold]),unsigned(m[BusWindow::Demand]),unsigned(m[BusWindow::Feedback]),
        unsigned(m[BusWindow::Exchange]),unsigned(m[BusWindow::Silence]),unsigned(m[Priority]),unsigned(m[Other]));
    }
  }
};
}

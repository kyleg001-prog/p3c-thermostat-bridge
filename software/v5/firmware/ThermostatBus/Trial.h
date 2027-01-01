#pragma once
#include "Fields.h"

namespace bus {
// One USB-armed, bounded run. No wireless or automatic startup path.
struct Trial {
  static constexpr unsigned limit=4;
  static constexpr uint32_t duration=300000, spacing=25000;
  enum State { Ready, Active, Finished, Halted };
  State state=Ready;
  unsigned count=0, replies=0;
  uint32_t began=0,last=0;
  size_t pos=0;
  bool consume(char c) {
    constexpr char key[]="!REPORT-4-READS\n";
    if(c=='!') pos=0;
    if(c!=key[pos]) {pos=0;return false;}
    if(++pos!=sizeof(key)-1) return false;
    pos=0; return true;
  }
  bool start(uint32_t t,bool member) {
    if(state!=Ready || !member) return false;
    began=t; state=Active; return true;
  }
  void stop() { state=Halted; }
  static bool damaged(const DirectFields &f,const Monitor &m) {
    return f.conflict || f.fault || m.discarded || m.badCrc || m.rejected;
  }
  int due(uint32_t t,bool member,const DirectFields &f,const Monitor &m) {
    if(state!=Active) return -1;
    if(!member || damaged(f,m)) {stop();return -1;}
    if(t-began>=duration-1000) {stop();return -1;}
    if(count!=replies || count>=limit || (count && t-last<spacing) || !f.ready(m,t)) return -1;
    return count%2?2:1; // zone 3107, then both targets 4903
  }
  void issued(uint32_t t) { ++count; last=t; }
  void received(const DirectFields &f,const DirectSamples &s) {
    if(state!=Active) return;
    if(f.outcome!=Outcome::Received || f.fault || f.conflict || replies+1!=count ||
       f.active!=(count%2?1u:2u) ||
       (f.active==1 ? !s.zone.stamp.valid : !s.lower.stamp.valid || !s.upper.stamp.valid)) {
      stop();return;
    }
    if(++replies==limit) state=Finished;
  }
};
inline int16_t hundredthsC(int f100) {
  return int16_t(((f100-3200)*5+4)/9); // valid input is at least 32 F
}
struct Snapshot {
  int room=-1,heat=-1,cool=-1,running=-1;
};
inline Snapshot snapshot(const DirectSamples &s,const Monitor &m,uint32_t t) {
  Snapshot v;
  if(s.zone.stamp.fresh(t)) v.room=hundredthsC(s.zone.value);
  if(s.lower.stamp.fresh(t) && s.upper.stamp.fresh(t) && s.lower.value<s.upper.value) {
    v.heat=hundredthsC(s.lower.value); v.cool=hundredthsC(s.upper.value);
  }
  auto recent=[t](const Stamp &x){return x.fresh(t) && t-x.time<=20000;};
  const auto &stage=m.obs.samples[Stage], &cool=m.obs.samples[CoolByte];
  // Never guess a compressor state, system mode or fan selection.
  if(recent(stage.stamp) && recent(cool.stamp) && recent(m.rpm) &&
     !cool.value && stage.value>=0 && stage.value<=2)
    v.running=(stage.value?1:0)|(m.rpmValue?4:0);
  return v;
}
}

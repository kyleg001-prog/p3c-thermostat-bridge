#pragma once
#include "Bridge.h"
#include <stdio.h>

// A read of this cache never triggers a transaction on the equipment bus.
// One fixed-width ZCL string keeps all observations from the same instant.
namespace edge_diag {
constexpr uint16_t cluster=0xfc26, attribute=0;
enum State { Starting, Online, Recovering, Paused, Fault, Stale, Pending, Verifying, Ready };
struct Snapshot {
  uint8_t length=28;
  char text[29]={};
};
static_assert(sizeof(Snapshot)==30,"ZCL length, characters and local terminator");
inline unsigned temperature(const bus::Sample &s,uint32_t t) {
  return s.stamp.fresh(t) && s.value>=-640 && s.value<=4000 && s.value!=-1 ?
    unsigned(uint16_t(s.value)):0x8000u;
}
inline State status(const bus::Bridge &b,uint32_t t,bool ready,bool paused,bool recovering) {
  if(!ready || b.fault!=bus::Bridge::Healthy) return Fault;
  if(paused) return Paused;
  if(recovering || b.installing || (b.gap.warming && b.gap.sawDamage)) return Recovering;
  if(b.profile!=bus::Bridge::Accessory || !b.identified || b.gap.warming)
    return t<120000u ? Starting:Stale;
#ifdef LATEST_TARGET
  if(b.busy())return bus::latest.state==bus::LatestTarget::Pending ? Pending:Verifying;
  if(b.armed && b.writeEvidence(t))return Ready;
#endif
  return b.statusReply.valid && t-b.statusReply.time<30000u && b.plan.recent(t) ? Online:Stale;
}
inline Snapshot encode(const bus::Monitor &m,uint32_t t,State state) {
  Snapshot s;
  const auto &stage=m.obs.samples[bus::Stage];
  const unsigned heat=stage.stamp.fresh(t) && t-stage.stamp.time<20000 &&
    stage.value>=0 && stage.value<=3 ? unsigned(stage.value):15u;
  // B1, milliseconds, signed F/16 twice, RPM, CFM, stage, link state.
  snprintf(s.text,sizeof(s.text),"B1%08X%04X%04X%04X%04X%X%X",unsigned(t),
    temperature(m.obs.samples[bus::Outdoor],t),temperature(m.obs.samples[bus::Supply],t),
    m.rpm.fresh(t) && t-m.rpm.time<20000 ? unsigned(m.rpmValue):0xffffu,
    m.flow.fresh(t) && t-m.flow.time<20000 ? unsigned(m.flowValue):0xffffu,heat,unsigned(state));
  return s;
}
// B2 preserves all offsets and adds fault, phase, cause and recovery path.
struct HistorySnapshot {
  uint8_t length=32;
  char text[33]="B20000000080008000FFFFFFFFF00000";
};
static_assert(sizeof(HistorySnapshot)==34,"ZCL history string length");
inline HistorySnapshot withHistory(const Snapshot &s,uint16_t history) {
  HistorySnapshot v;
  snprintf(v.text,sizeof(v.text),"B2%.26s%04X",s.text+2,unsigned(history));
  return v;
}
}

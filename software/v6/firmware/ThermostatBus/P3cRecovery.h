#pragma once
#include <stdint.h>
#include "Bridge.h"

namespace p3c {
// A restart cannot override an address conflict, bad data, transport/echo
// error, refusal, or divergent readback. No command survives any recovery.
struct Recovery {
  static constexpr uint32_t restartMs=300000, healthyMs=600000;
  uint32_t serial=0, since=0, healthySince=0, loggedAt=0;
  uint64_t saved=0, record=0;
  bool observing=false, healthy=false, spent=false, stored=true, logged=false;
  enum Action { None, Save, Restart, Rearm };
#ifdef P3C_FAULT_TELEMETRY
  enum Route { Legacy, Backoff, TimedRestart, Watching, Latched };
  uint16_t history=0;
  static uint16_t pack(unsigned fault,unsigned phase,unsigned cause,Route route) {
    if(!fault || fault>9 || phase>7 || cause>6)return 0;
    return (fault<<12)|(phase<<8)|((fault==bus::Bridge::Interference?cause:0)<<4)|route;
  }
  void importLegacy() {
    history=pack(saved&255,(saved>>8)&15,(saved>>12)&15,Legacy);
  }
  uint16_t routed(Route route) const {return history ? uint16_t((history&0xfff0)|route) : 0;}
#endif
  static bool transient(const bus::Bridge &b) {
    using B=bus::Bridge;
    if(b.rejectedAtStop)return false;
    return b.fault==B::Timeout || b.fault==B::Expired || b.fault==B::RadioLost ||
      (b.fault==B::Interference && (b.interference==B::WindowReset ||
        b.interference==B::FrameBeforeReply));
  }
  void notice(const bus::Bridge &b,uint32_t now) {
    if(b.stopSerial==serial)return;
    serial=b.stopSerial;
    const bool watch=transient(b);
#ifdef P3C_FAULT_TELEMETRY
    history=pack(b.stopFault,b.stopPhase,b.stopSource,watch ? Watching : Latched);
#endif
    if(watch && !observing)since=now;
    observing=watch;healthy=false;
    // First unresolved control loss or latched stop, never the contents of a command.
    if(!b.missedPoll && !b.missedRead && !b.interruptedTarget &&
       (!logged || now-loggedAt>=healthyMs))
      record=(uint64_t(now/1000)<<32) | (uint64_t(b.stopRow)<<16) |
             (b.stopSource<<12) | (b.stopPhase<<8) | b.stopFault;
  }
  Action step(const bus::Bridge &b,const bus::Monitor &m,uint32_t now,bool permitted,
              uint32_t silentMs,bool waiting) {
    using B=bus::Bridge;
    const bool safe=permitted && !m.samSource && !m.diagInUse && !b.installing && !b.gap.discovery;
    const bool serving=safe && !b.fault && b.profile==B::Accessory &&
      b.statusReply.valid && now-b.statusReply.time<30000 && b.plan.recent(now);
    if(serving)observing=false;
    if(!serving)healthy=false;
    else if(!healthy){healthy=true;healthySince=now;}
    if(!stored || !safe || silentMs<bus::BusWindow::silence || b.busy() || b.pending || b.answer.n ||
       b.tx.rows || m.partial())return None;
    if(observing && !spent && !b.rejectedAtStop && now-since>=restartMs && b.profile==B::Listen &&
       !b.armed && !waiting && (transient(b) || !b.fault) && b.gap.open(m,now,silentMs))
      return Restart;
    if(record && b.profile==B::Listen)return Save;
    if(spent && healthy && now-healthySince>=healthyMs && b.gap.open(m,now,silentMs))
      return Rearm;
    return None;
  }
};
}

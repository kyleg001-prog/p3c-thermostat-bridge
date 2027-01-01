#pragma once
#include "Bus.h"

namespace bus {
// Only initiate after we saw both halves of a normal wall/indoor exchange.
// Last-byte time comes from the UART drain, including fragments without a CRC.
// Responses to an explicit request to our own address use a separate path.
struct BusWindow {
  static constexpr uint32_t silence=80, recovery=60000;
  // Only an established, idle accessory can opt in to the shorter window.
  // Both paths discard the old exchanges and invalidate authorization.
  static constexpr uint32_t brief=8000, isolation=120000;
  uint32_t hold=recovery, briefCount=0, fullCount=0, backoffCount=0;
  uint32_t (*randomWord)()=nullptr;
  uint32_t runs=0, firstLoss=0, runBytes=0, runCrc=0;
  bool sawDamage=false, grouping=false;
  enum Wait { Standard, Short, Backoff, Sustained } wait=Standard;
  uint32_t jitter(uint32_t range) const {return randomWord?randomWord()%range:0;}
  uint32_t completed=0, dirty=0, requestAt=0, closedAt=0;
  uint32_t crcErrors=0, dropped=0, invalid=0;
  uint16_t row=0;
  bool waiting=false, closed=false, warming=true;
  bool discovery=false;
  uint32_t lastDiscovery=0;
  void reset(uint32_t now) {
    waiting=closed=false; completed=0; dirty=now; warming=true;hold=recovery;
    grouping=false;wait=Standard;
  }
  bool refresh(const Monitor &m,uint32_t now,bool idleAccessory=false) {
    if(discovery && now-lastDiscovery>=180000) discovery=false;
    if(crcErrors!=m.badCrc || dropped!=m.discarded || invalid!=m.rejected) {
      const uint32_t lost=m.discarded-dropped;
      const uint32_t newRuns=m.lossRuns-runs, failures=m.badCrc-crcErrors;
      // One damaged frame can trickle through several UART reads and a
      // final gap flush. Every new discard restarts the quiet interval.
      const bool same=grouping && !newRuns && warming;
      if(!same){firstLoss=now;runBytes=runCrc=0;}
      runBytes+=lost;runCrc+=failures;
      const bool safe=idleAccessory && !discovery && !m.samSource && !m.diagInUse &&
        invalid==m.rejected && lost && (same || newRuns) &&
        ((!warming && completed>=3) || (warming && grouping && wait!=Standard));
      Wait kind=Standard;
      uint32_t ms=recovery;
      if(safe) {
        const bool isolated=!sawDamage || now-dirty>=isolation;
        if(runBytes>64 || now-firstLoss>100 || newRuns>1 ||
           (same && wait==Sustained) || (!same && !isolated && wait!=Short)) {
          kind=Sustained;
          ms=same && wait==Sustained?hold:recovery+jitter(15001);
        } else if(same) {
          kind=wait;ms=hold;
        } else if(isolated) {
          kind=Short;ms=brief;
        } else {
          kind=Backoff;ms=12000+jitter(8001);
        }
      }
      // Count entries into a wait class, including any escalation.
      if(!same || wait!=kind){
        if(kind==Short)++briefCount;
        else if(kind==Backoff)++backoffCount;
        else ++fullCount;
      }
      crcErrors=m.badCrc; dropped=m.discarded; invalid=m.rejected;
      sawDamage=true;reset(now);
      runs=m.lossRuns;grouping=true;wait=kind;hold=ms;
      return false;
    }
    if(warming && now-dirty>=hold && (wait==Standard || (!m.partial() && completed>=3))) warming=false;
    if(closed && now-closedAt>500) closed=false;
    if(waiting && now-requestAt>600) waiting=false;
    return true;
  }
  void observe(const uint8_t *p,uint32_t now) {
    auto src=be16(p+2), dst=be16(p);
    closed=false;
    if((src>>8)==0x1f || (dst>>8)==0x1f) {discovery=true;lastDiscovery=now;reset(now);return;}
    bool normal=!p[5] && !p[6] && p[4]>=3 && !p[8];
    if(waiting && normal && now-requestAt<=600 && src==0x4001 && dst==0x2001 &&
       p[7]==6 && be16(p+9)==row) {
      closed=true; closedAt=now;
      if(completed<10) ++completed;
    }
    waiting=normal && src==0x2001 && dst==0x4001 && (p[7]==11 || p[7]==12);
    if(waiting) {row=be16(p+9);requestAt=now;}
  }
  enum Gate { Open, Hold, Demand, Feedback, Exchange, Silence, GateCount };
  Gate gate(const Monitor &m,uint32_t now,uint32_t quiet) const {
    if(discovery || warming || completed<3 || crcErrors!=m.badCrc ||
       dropped!=m.discarded || invalid!=m.rejected || !m.wall || !m.indoor)return Hold;
    if(m.demandFrames<3 || !m.obs.demandTime.fresh(now) ||
       now-m.obs.demandTime.time>=25000)return Demand;
    if(!m.obs.feedbackTime.fresh(now) || now-m.obs.feedbackTime.time>=25000)return Feedback;
    if(!closed || waiting || now-closedAt>500)return Exchange;
    if(quiet<silence || now-closedAt<silence)return Silence;
    return Open;
  }
  bool open(const Monitor &m,uint32_t now,uint32_t quiet) const {
    return gate(m,now,quiet)==Open;
  }
};
}

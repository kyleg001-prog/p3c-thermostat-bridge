#pragma once
#include "RadioChannels.h"
#include <stdint.h>

// Individual parent-link failures can be transient. Require several
// separated observations and cancel on any confirmed delivery.
struct ParentLoss {
  uint32_t start=0, last=0, repair=0;
  unsigned samples=0, attempts=0;
  void clear(){samples=0;}
  void lost(uint32_t now){
    if(!samples || now-last>12000u){start=last=now;samples=1;return;}
    if(now-last<2000u)return;
    last=now;
    if(samples<32)++samples;
  }
  bool due(uint32_t now) const {
    return samples>=6 && now-last<=12000u && last-start>=30000u &&
      (!attempts || now-repair>=300000u);
  }
  void requested(uint32_t now){clear();repair=now;++attempts;}
};

// Called under the Zigbee stack lock. Never steer, reset or erase a network.
struct SavedRetry {
  uint32_t since=0, interval=0;
  unsigned attempts=0;
  void wait(uint32_t now) {
    since=now;
    interval=attempts==0?15000u:attempts==1?30000u:attempts==2?60000u:
             attempts==3?120000u:300000u;
  }
  bool take(uint32_t now) {
    if(!interval || now-since<interval) return false;
    ++attempts; wait(now);
    return true;
  }
  void connected(){interval=0;attempts=0;}
};

// A leave may precede the steering result for the very same invitation.
// Never infer network membership from an event alone.
inline bool confirmedSteering(bool success,bool fresh,bool joined,unsigned channel) {
  return success && !fresh && joined && bridge_radio::valid(channel);
}

// Only used by the DevKit USB panel. No scheduled commissioning.
struct ManualJoins {
  unsigned attempts=0;
  uint32_t last=0;
  bool ready(uint32_t now,bool first,int error,int status) const {
    if(!attempts)return first && error==25;
    const bool interrupted=error==27 && status==-1;
    return attempts==1 && now-last>=90000u &&
           (interrupted || ((error==22 || error==27) && (status==10 || status==3)));
  }
  void consume(uint32_t now){last=now;++attempts;}
};

// Only a previously registered wall sends directed 030D queries in normal use.
// Observe two spaced queries after the clean interval, then use the existing
// gap and address checks. PollRecovery below can discard a missed poll.
struct AccessoryBoot {
  // Installed DevKit only. Local replies require the usual address, pause
  // and timing checks. Radio loss must not suppress directed SAM replies.
  static bool devkitReady(bool stored, bool paused) { return stored && !paused; }
  static bool mayJoin(bool invited, bool fresh, bool connected, bool busy) {
    return invited && fresh && !connected && !busy;
  }
  bool paused=false, started=false;
  unsigned queries=0;
  uint32_t last=0;
  void observe(uint32_t now,bool clean) {
    if(!clean || paused || started) {queries=0;return;}
    if(!queries || now-last>=25000) queries=1;
    else if(now-last<1000) return;
    else queries=2;
    last=now;
  }
  template<class B,class M>
  bool resume(B &b,const M &m,uint32_t now,uint32_t quiet,bool permitted) {
    if(b.gap.warming || b.installing || b.fault || paused) queries=0;
    if(started || paused || !permitted || queries<2 || now-last>=25000 ||
       b.profile!=B::Listen || !b.gap.open(m,now,quiet)) return false;
    started=b.start(B::Accessory,m,now);
    return started;
  }
};

// The bridge has already discarded all unsent data and revoked write proof.
// Only isolated, routine misses on an otherwise clean bus can skip startup.
struct PollRecovery {
  unsigned count=0, burst=0, reason=0, readTimeouts=0, interruptedTargets=0;
#ifdef P3C_VERIFY_RECOVERY
  unsigned uncertainControls=0;
#endif
  unsigned quickCount=0, misses=0, shortControls=0;
  unsigned systemChecks=0, zoneChecks=0, identityChecks=0;
  unsigned fullWaits() const {return count-quickCount-systemChecks-zoneChecks-identityChecks-shortControls;}
#ifdef LATEST_TARGET
  bool repeatCandidate=false;
  unsigned expectedReady=0, priorWrites=0, priorExpiries=0;
  unsigned repeatQuick=0,repeatFull=0;
  uint32_t priorRejected=0;
#endif
  static constexpr unsigned capacity=6;
  struct Event {
    uint32_t at=0,elapsed=0,wait=0,crc=0,discarded=0;
    unsigned cause=0,phase=0,row=0,src=0,dst=0,fn=0,other=0;
#ifdef LATEST_TARGET
    unsigned length=0;
    bool zeroAck=false;
#endif
  } events[capacity]{};
  uint32_t since=0, interval=0, activeSince=0;
  bool waiting(uint32_t now) {
    if(now-since>=interval)interval=0;
    return interval!=0;
  }
  template<class B,class M>
  bool defer(B &b,const M &m,AccessoryBoot &boot,uint32_t now,uint32_t jitter){
    const bool read=b.fault==B::Timeout && b.missedRead;
    const bool poll=b.fault==B::Interference && b.missedPoll;
    const bool target=b.fault==B::Interference && b.interference==B::FrameBeforeReply &&
      b.interruptedTarget;
#ifdef P3C_VERIFY_RECOVERY
    const bool uncertain=b.lostControl && !b.gap.discovery && b.gap.invalid==m.rejected;
#else
    constexpr bool uncertain=false;
#endif
    if(!boot.started || boot.paused || (!read && !poll && !target && !uncertain) ||
       b.profile!=B::Listen || b.busy() || b.pending || b.answer.n || b.armed ||
       b.installing || m.samSource || m.diagInUse)return false;
    const bool isolated=!count || now-activeSince>=120000u;
    bool allowQuick=isolated;
#ifdef LATEST_TARGET
    // One extra skip, only after fresh status restored the prior pair.
    // A second skip consumes the allowance. No chained extensions.
    const bool overlap=poll && b.interference==B::FrameBeforeReply;
    if(!isolated && repeatCandidate && overlap && now-activeSince>=15000u &&
       b.overlapReady==expectedReady && b.resumableRows(now) &&
       b.writes==priorWrites && b.replyExpired==priorExpiries &&
       m.rejected==priorRejected && m.discarded==events[(count-1)%capacity].discarded &&
       m.badCrc==events[(count-1)%capacity].crc)allowQuick=true;
#endif
    const bool quick=allowQuick && !target && !uncertain && (read ||
      (poll && b.interference==B::FrameBeforeReply && b.simpleOverlap)) &&
      !b.gap.warming && !b.gap.discovery && !m.partial() &&
      b.gap.crcErrors==m.badCrc && b.gap.dropped==m.discarded && b.gap.invalid==m.rejected;
#ifdef LATEST_TARGET
    if(!isolated && overlap){
      if(quick)++repeatQuick;else ++repeatFull;
    }
    repeatCandidate=isolated && quick && overlap && b.resumableRows(now);
    if(repeatCandidate){
      expectedReady=b.overlapReady+1;
      priorWrites=b.writes;priorExpiries=b.replyExpired;priorRejected=m.rejected;
    }
#endif
    if(now-activeSince>=1800000u)burst=0;
    if(!quick && burst<3)++burst;
    ++count;reason=unsigned(b.interference);
    if(read)++readTimeouts;
    if(target)++interruptedTargets;
    if(poll)++misses;
    since=now;
    interval=quick ? 0u : burst==1 ? 65000u+jitter%15001u :
             burst==2 ? 120000u+jitter%30001u : 1800000u+jitter%60001u;
#ifdef P3C_VERIFY_RECOVERY
    // Preserve burst escalation and every cold-start check. The short
    // window was classified before stop() invalidated all control state.
    const bool shortListen=uncertain && isolated && burst==1 &&
      b.interference==B::WindowReset && (b.stopPhase==B::ModeDue || b.stopPhase==B::VerifyDue) &&
      b.gap.warming && b.gap.wait==bus::BusWindow::Short && !b.damaged(m);
    if(shortListen) {
      interval=5000u+jitter%3001u;
      ++shortControls;
    }
#endif
#ifdef LATEST_TARGET
    // Count this as a startup for escalation. A second miss in the burst
    // still gets the normal second backoff. No retained samples or grant.
    const bool recheck=!quick && isolated && burst==1 && !target && !uncertain && !m.partial() &&
      !b.gap.discovery && b.gap.crcErrors==m.badCrc && b.gap.dropped==m.discarded &&
      b.gap.invalid==m.rejected &&
      ((read && b.pollLoss && (b.timeoutRow==0x3b02 || b.timeoutRow==0x3b03)) ||
       (overlap && b.identityAck && !b.gap.warming));
    if(recheck){
      if(read){
        if(b.timeoutRow==0x3b02)++systemChecks;
        else ++zoneChecks;
        interval=12000u+jitter%8001u;
      }
      else {++identityChecks;interval=8000u+jitter%4001u;}
    }
    b.pollLoss=b.identityAck=false;
#endif
    const bool frame=reason==B::FrameBeforeReply;
    Event &e=events[(count-1)%capacity];e={};
    e.at=now;e.wait=interval;e.crc=m.badCrc;e.discarded=m.discarded;
    e.cause=target?7u:read?8u:reason;
    e.elapsed=read?now-b.sentAt:frame?b.overlapMs:now-b.replyAt;
    e.phase=read?unsigned(b.timeoutPhase):b.droppedPhase;
    e.row=read?b.timeoutRow:b.droppedRow;
#ifdef P3C_VERIFY_RECOVERY
    if(uncertain) {
      ++uncertainControls;
      e.cause=9;e.phase=b.stopPhase;e.row=b.stopRow;e.elapsed=now-b.sentAt;
      b.lostControl=false;b.follow=b.checkedOther=b.settling=false;
      b.lastSeen={};b.lastWanted={};
    }
#endif
    if(frame) {
      e.src=b.followingSrc;e.dst=b.followingDst;e.fn=b.followingFn;e.other=b.followingRow;
#ifdef LATEST_TARGET
      e.length=b.followingLength;e.zeroAck=b.followingZeroAck;
#endif
    }
    b.interruptedTarget=b.missedRead=b.missedPoll=false;b.interference=B::NoneSeen;b.fault=B::Healthy;
    b.command={};b.baseline={};b.simpleOverlap=false;
    if(quick) {
      ++quickCount;activeSince=now;
      // Answer only new requests. Discard the previous bus opening.
      b.profile=B::Accessory;b.next=0x3b02;b.lastPoll=now;
      b.gap.closed=b.gap.waiting=false;
#ifdef LATEST_TARGET
      if(poll)b.resumeRows(now);
#endif
      if(read){b.lateRow=b.timeoutRow;b.lateSince=now;}
    } else {
      boot={};
#ifdef P3C_VERIFY_RECOVERY
      if(shortListen) {
        // refresh() cleared all exchanges. Keep its loss accounting so
        // trailing bytes can extend or revoke the shortened wait.
        b.gap.hold=interval;
        b.rebuildLeft=4;
      } else
#endif
      b.gap.reset(now);
#ifdef LATEST_TARGET
      // Any subsequent damage or discovery resets hold to 60 s.
      if(recheck)b.gap.hold=interval;
#endif
    }
    return true;
  }
};

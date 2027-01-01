#pragma once
#include "BusWindow.h"
#include "SamSetup.h"
#include "ControlPlan.h"
#ifdef DEVKIT_TRACE_RX
#include "ControlTrace.h"
#if defined(WALL_FAN_CONTROL) && defined(DEVKIT_ROUTER)
#define LATEST_TARGET
#include "LatestTarget.h"
#include "PollTrace.h"
#endif
#endif
#include "Trial.h"
#if defined(P3C_VERIFY_RECOVERY) && (!defined(P3C) || !defined(LATEST_TARGET) || !defined(AUTO_RESUME) || defined(DEVKIT_ROUTER_MIGRATION))
#error Test39 requires the complete P3c router build
#endif
#if defined(WALL_FAN_CONTROL) && (!defined(NORMAL_CONTROLS) || !defined(EDGE_DIAGNOSTICS))
#error Fan control requires normal controls with Edge diagnostics
#endif
#if defined(NORMAL_CONTROLS) && defined(SUPERVISED_HEAT_TEST)
#error Select only one control profile
#endif

namespace bus {
struct Packet {
  uint8_t b[163]={};
  size_t n=0;
  bool make(uint16_t to,uint16_t from,uint8_t fn,uint16_t row,const uint8_t *data=nullptr,size_t size=0) {
    n=0;
    if(size>150 || (size && !data)) return false;
    if(fn==11 || fn==12) {
      if(to!=0x2001) return false;
      if(fn==11 && (size || !(from==0x9301 ? (row==0x3107 || row==0x4903) :
         from==0x9201 && (row==0x3b02 || row==0x3b03)))) return false;
      if(fn==12 && (from!=0x9201 || !((row==0x3b02 && size==29) || (row==0x3b03 && size==150)) ||
         data[0] || data[1] || !(row==0x3b02 ? data[2]==16 :
         (data[2]==1 || data[2]==4 || data[2]==8 || data[2]==12 || data[2]==16)))) return false;
    } else if((fn!=6 && fn!=21) || from!=0x9201 || (to!=0x2001 && (to>>8)!=0x1f)) return false;
    uint8_t h[]={uint8_t(to>>8),uint8_t(to),uint8_t(from>>8),1,uint8_t(size+3),0,0,fn,0,uint8_t(row>>8),uint8_t(row)};
    memcpy(b,h,11);
    if(size) memcpy(b+11,data,size);
    n=size+13;
    auto c=crc(b,n-2); b[n-2]=uint8_t(c); b[n-1]=uint8_t(c>>8);
    return true;
  }
};

struct Echo {
  Packet sent;
  size_t pos=0;
  uint32_t start=0;
  void expect(const Packet &p,uint32_t t){sent=p;pos=0;start=t;}
  enum Action { Forward, Absorb, Collision };
  Action feed(uint8_t b,uint32_t t) {
    if(pos>=sent.n) return Forward;
    if(t-start>100 || b!=sent.b[pos++]) {sent={};return Collision;}
    if(pos==sent.n) sent={};
    return Absorb;
  }
  bool missed(uint32_t t) const {return pos<sent.n && t-start>100;}
};

struct Bridge {
  using R=ControlPlan::Result;
  enum Profile { Listen, Telemetry, Accessory };
  enum Fault { Healthy, AddressBusy, Interference, Timeout, Refused, BadRow, Transport, Diverged, Expired, RadioLost };
  enum Phase { Rest, Queued, Notify, ModeDue, ModeSent, VerifyDue, Verifying, Done };
  Profile profile=Listen;
  Fault fault=Healthy;
  enum InterferenceSource { NoneSeen, DuplicateReply, DiscoveryDuringRequest,
    FrameBeforeReply, UnexpectedResponse, WindowReset, EchoMismatch };
  InterferenceSource interference=NoneSeen;
  bool missedPoll=false;
  bool missedRead=false;
  bool interruptedTarget=false;
#ifdef P3C_VERIFY_RECOVERY
  bool lostControl=false, rejectedAtStop=false;
  unsigned stopPhase=0,stopRow=0,stopFault=0,stopSource=0;
  uint32_t stopSerial=0;
#endif
  uint16_t droppedRow=0, followingRow=0;
  unsigned droppedPhase=0, followingFn=0;
  uint16_t followingSrc=0, followingDst=0, lateRow=0;
  uint32_t overlapMs=0, lateSince=0;
  unsigned lateIgnored=0;
  bool simpleOverlap=false;
#ifdef LATEST_TARGET
  // Candidates for a shorter listen-only startup, never for retaining rows.
  bool pollLoss=false, identityAck=false;
  unsigned followingLength=0;
  bool followingZeroAck=false;
  bool established(uint32_t now) const {
    return !busy() && !tx.rows && !lateRow && !polls.rebuilding && !awaitingStatus &&
      !gap.discovery && gap.completed>=3 && writeEvidence(now);
  }
#endif
  uint16_t timeoutRow=0;
  Phase timeoutPhase=Rest;
  // Only a never-sent identity answer may be discarded here. A frame
  // already handed to the UART, an address conflict or any other fault
  // stays on the normal stop path.
  bool dropUnsentIdentity(){
    if(!initialSearch || profile!=Accessory || fault || busy() || armed ||
       pending || tx.rows || answer.n!=133 ||
       (be16(answer.b)!=0x1f01 && be16(answer.b)!=0x2001) ||
       answer.b[7]!=6 || be16(answer.b+9)!=0x0104)return false;
    sam.last=SamSetup::ReplyLost;
    stop(Healthy);
    return true;
  }
  void interfered(InterferenceSource reason){
    if((reason==FrameBeforeReply || reason==WindowReset) && dropUnsentIdentity())return;
    if(fault==Healthy){
      interference=reason;
      if(reason==WindowReset && answer.n>=13) {
        droppedRow=be16(answer.b+9);droppedPhase=unsigned(phase);
        followingSrc=followingDst=followingRow=0;followingFn=0;simpleOverlap=false;
      }
      // An unsent wall identity/status answer is disposable. Never retry
      // a transaction, a wall write acknowledgement or a discovery reply.
      missedPoll=profile==Accessory && !busy() && !pending && !installing &&
        (reason==FrameBeforeReply || reason==WindowReset) &&
        answer.n>=13 && answer.b[7]==6 && be16(answer.b)==0x2001 &&
        (be16(answer.b+9)==0x0104 || be16(answer.b+9)==0x030d);
    }
    stop(Interference);
  }
  Phase phase=Rest;
  BusWindow gap;
  DirectSamples direct;
  ControlPlan plan;
  Policy limits{};
  Candidate tx;
  Preview baseline{};
  ControlRequest command{};
#ifdef LATEST_TARGET
  bool follow=false;
  uint32_t followAt=0;
  unsigned unsentExpired=0,replyExpired=0,coalesced=0;
#endif
  uint32_t sentAt=0,requested=0,grant=0,replyAt=0,lastPoll=0,discovery=0;
  unsigned reads=0,writes=0,answers=0,verified=0,blocked=0;
  bool reject(uint32_t now,ControlRequest r,const char *why){
#ifdef DEVKIT_TRACE_RX
    blocks.record(now,r,why);
#else
    (void)now;(void)r;(void)why;
#endif
    ++blocked;return false;
  }
#ifdef DEVKIT_TRACE_RX
  unsigned rebuildLeft=0,fastReads=0;
#ifdef NORMAL_CONTROLS
  const char *gateReason(uint32_t now) const {
    if(fault || profile!=Accessory)return "inactive";
    if(installing)return "discovery";
    if(gap.warming)return "rx-wait";
    if(busy())return phase==Queued?"queued":"verifying";
    if(pending || answer.n)return "bus-busy";
    if(!statusReply.valid || now-statusReply.time>=30000)return "wall-status";
    if(pairs<2)return "matching-rows";
    if(!writeEvidence(now))return "wall-data";
    return "grant-closed";
  }
#endif
#endif
  uint16_t pending=0, next=0, lastReply=0;
  bool armed=false, identified=false, installing=false;
  Packet answer;
  Stamp pushed;
  // Count only validated headers, never names, schedules or whole payloads.
  unsigned identityQueries=0, statusQueries=0, wallPushes=0, broadcasts=0, otherWrites=0;
  unsigned addressed=0;
  uint16_t lastQuery=0,lastUpdate=0;
  Stamp contact;
#if defined(SUPERVISED_HEAT_TEST) || defined(NORMAL_CONTROLS)
  // A read response is never counted as a wall push.
  Stamp statusReply, systemRead, pair;
#ifdef NORMAL_CONTROLS
  static constexpr Policy operating{true,55,80,65,85,2};
  Preview stable{};
#ifdef LATEST_TARGET
  PollTrace polls;
  // Transient only, between the frame callback and same-loop recovery.
  // No command, status ACK, grant or outbound packet can be restored.
  struct OverlapRows {
    ControlPlan data{};
    Stamp system{},complete{},wall{};
    Preview values{};
    uint32_t pollAt=0;
    uint16_t due=0;
  } overlapRows;
  unsigned keptStatus=0,keptIdentity=0,overlapReady=0,overlapLost=0;
  uint32_t keptAt=0,overlapReadyMs=0;
  bool awaitingStatus=false;
  void dropOverlap(){
    overlapRows={};
    if(awaitingStatus){++overlapLost;awaitingStatus=false;}
  }
  bool resumableRows(uint32_t now) const {
    const auto &s=overlapRows;
    return s.due && now-replyAt<=15 && s.wall.fresh(now) &&
      s.data.recent(now) && now-s.complete.time<25000;
  }
  void resumeRows(uint32_t now){
    if(!resumableRows(now))return;
    const auto &s=overlapRows;
    plan=s.data;systemRead=s.system;pair=s.complete;stable=s.values;pairs=2;
    lastPoll=s.pollAt;next=s.due;
    identified=true;addressed=2;contact=s.wall;
    // stop() removed the previous status. Require another actual 030D
    // reply. take() also needs a new equipment exchange before a write.
    awaitingStatus=true;keptAt=now;
    if(droppedRow==0x030d)++keptStatus;else ++keptIdentity;
  }
  // Normal reads alternate. Only borrow time after the same row has
  // already waited a complete nominal cycle and all write evidence is fresh.
  bool catchUpDue(uint32_t now) const {
    return profile==Accessory && reads && !rebuildLeft && !busy() && !pending &&
      !installing && writeEvidence(now) && plan.rowAge(next,now)>=16000;
  }
  // The first read still waits for the full hold. Shorten only the
  // remaining three intervals while the same isolated loss is in scope.
  unsigned pollSpacing(uint32_t now) const {
    if(profile==Telemetry)return 25000;
    if(profile==Accessory && rebuildLeft && rebuildLeft<4 &&
       gap.wait==BusWindow::Short && now-gap.dirty<=35000)
      return gap.runCrc?4000:3000;
    return now-lastPoll<8000 && catchUpDue(now)?6000:8000;
  }
  void tracePoll(const Monitor &m,uint32_t now,uint32_t quiet,bool network) {
    if(profile!=Accessory || fault || busy() || !network || !reads ||
       pending || !canPoll(now)){polls.reset();return;}
    if(now-lastPoll<pollSpacing(now)){polls.sample(now,0);return;}
    unsigned reason=gap.gate(m,now,quiet);
    if(answer.n || m.partial())reason=PollTrace::Priority;
    else if(installing)reason=BusWindow::Hold;
    else if(!reason)reason=PollTrace::Other;
    polls.sample(now,reason);
  }
#endif
  int pairs=0;
  bool checkedOther=false;
  bool settling=false;
  unsigned declined=0;
  Preview lastSeen{}, lastWanted{};
  void clearProof(){statusReply={};systemRead={};pair={};stable={};pairs=0;}
  bool matches(Preview v) const {
    return v.ok && stable.ok && v.heat==stable.heat && v.cool==stable.cool &&
      v.mode==stable.mode && v.fan==stable.fan;
  }
  void polled(uint16_t reg,uint32_t now) {
    if(reg==0x3b02){systemRead={now,true};return;}
    const auto v=current(now);
    if(!systemRead.valid || now-systemRead.time>=25000 || !v.ok) {clearProof();return;}
    systemRead={};
#ifdef LATEST_TARGET
    if(pair.valid)polls.pairInterval(now-pair.time);
#endif
    pairs=pair.valid && now-pair.time<25000 && matches(v)?2:1;
    stable=v;pair={now,true};
  }
#else
  int stableHeat=0, pairs=0, testTarget=0;
  void clearProof(){statusReply={};systemRead={};pair={};stableHeat=pairs=0;}
  void polled(uint16_t reg,uint32_t now) {
    if(reg==0x3b02){systemRead={now,true};return;}
    const auto v=current(now);
    if(!systemRead.valid || now-systemRead.time>=25000 || !v.ok || v.mode || v.fan ||
       v.cool!=78 || (v.heat!=69 && v.heat!=70)) {clearProof();return;}
    systemRead={};
    pairs=(pair.valid && now-pair.time<25000 && stableHeat==v.heat)?2:1;
    pair={now,true};stableHeat=v.heat;
  }
  int testProof(uint32_t now) const {
    auto v=current(now);
    if(profile!=Accessory || fault || installing || gap.warming || !identified || addressed<2 ||
       !statusReply.valid || now-statusReply.time>=30000 || !pair.valid || now-pair.time>=25000 ||
       pairs!=2 || !plan.recent(now) || !v.ok || v.heat!=stableHeat || v.mode || v.fan ||
       v.cool!=78 || writes!=verified || writes>=2 || v.heat!=(writes?69:70)) return 0;
    return writes?70:69;
  }
  int testReady(uint32_t now) const {
    return (armed || busy() || pending || answer.n)?0:testProof(now);
  }
  bool allowTest(uint32_t now,int target) {
    if(!target || testReady(now)!=target) return false;
    limits={true,69,70,78,78,2};baseline=current(now);testTarget=target;
    grant=now;armed=true;return true;
  }
#endif
#endif
  bool writeEvidence(uint32_t now) const {
#ifdef NORMAL_CONTROLS
    return profile==Accessory && !fault && !installing && !gap.warming && identified && !initialSearch &&
      addressed>=2 && statusReply.valid && now-statusReply.time<30000 &&
      pair.valid && now-pair.time<25000 && pairs==2 && plan.recent(now) && matches(current(now));
#elif defined(SUPERVISED_HEAT_TEST)
    return testTarget && testProof(now)==testTarget;
#else
    return identified && pushed.fresh(now);
#endif
  }
  bool canPoll(uint32_t now) const {
    if(initialSearch)return false;
    return identified || (addressed>=2 && contact.fresh(now));
  }
  bool busy() const {return phase!=Rest && phase!=Done;}
  void stop(Fault f) {
#ifdef P3C_VERIFY_RECOVERY
    if(fault==Healthy && f!=Healthy) {
      stopPhase=phase;stopFault=f;stopRow=pending;stopSource=interference;
      ++stopSerial;
      // Never infer success. Mode writes require the narrower post-ACK
      // conditions in tick(). Always discard the remaining transaction.
      const bool single=tx.rows==1 && ((command.cluster==0x202 &&
        command.attribute==0 && tx.zones[2]==1) || (command.cluster==0x201 &&
        (command.attribute==0x11 || command.attribute==0x12) &&
        (tx.zones[2]==4 || tx.zones[2]==8 || tx.zones[2]==12)));
      const bool phaseOk=(phase==Notify && pending==0x3b03) ||
        (phase==VerifyDue && !pending) ||
        (phase==Verifying && (pending==0x3b02 || pending==0x3b03));
      lostControl=profile==Accessory && identified && !installing && !gap.discovery &&
        single && phaseOk && !answer.n &&
        ((f==Timeout && pending) || (f==Interference && interference==WindowReset) ||
         (f==Expired && phase==VerifyDue));
    }
#endif
#ifdef LATEST_TARGET
    pollLoss=identityAck=false;
    dropOverlap();
    latest.cancel();
    polls.interrupt();
    polls.reset();
#endif
#ifdef DEVKIT_TRACE_RX
    rebuildLeft=0;
#endif
    lateRow=0;
#ifdef NORMAL_CONTROLS
    clearProof();
#elif defined(SUPERVISED_HEAT_TEST)
    clearProof();testTarget=0;
#endif
    if(fault==Healthy) fault=f;
    if(initialSearch && f!=Healthy)
      sam.last=f==AddressBusy ? SamSetup::Conflict : SamSetup::ReplyLost;
    sam.echoes=0;sam.live=false;
    setupOpen=prepared=initialSearch=false;
    profile=Listen; armed=false; pending=0; answer={}; tx={}; plan={}; direct={};
    phase=Rest; identified=false; pushed={}; addressed=0; contact={};
  }
  SamSetup sam;
  bool setupOpen=false, prepared=false, initialSearch=false;
  // Re-evaluate on every pass, including a saved rejoin. A busy bus can
  // postpone preparation but cannot consume an unregistered membership.
  void maintainSetup(const Monitor &m,bool enabled) {
    setupOpen=enabled && sam.mode==SamSetup::Pending && profile==Listen &&
      !fault && !m.samSource && !m.diagInUse;
    if(!setupOpen)prepared=false;
  }
  bool damaged(const Monitor &m) const {
    return gap.crcErrors!=m.badCrc || gap.dropped!=m.discarded || gap.invalid!=m.rejected;
  }
  bool setupSafe(const Monitor &m,bool linked) {
    if(fault || profile!=Listen || sam.mode!=SamSetup::Pending ||
       m.samSource || m.diagInUse) setupOpen=false;
    if(!setupOpen || !linked || damaged(m))prepared=false;
    return setupOpen && linked && !damaged(m);
  }
  bool prepareSetup(const Monitor &m,uint32_t now,uint32_t quiet,bool linked) {
    if(!setupSafe(m,linked) || prepared || installing || m.partial() ||
       !gap.open(m,now,quiet))return false;
    prepared=true;
    return true;
  }
  // Called only on CRC-valid frames before observe closes the normal gap.
  bool claimSetup(const Monitor &m,const uint8_t *p,uint32_t now,bool linked) {
    using S=SamSetup;
    const auto src=be16(p+2),dst=be16(p);
    const bool installer=(src>>8)==0x1f;
    if(installer) sam.search(now);
    if(sam.mode!=S::Pending || profile!=Listen)return false;
    if(dst!=0x9201 || (!installer && src!=0x2001))return false;
    const bool identity=p[4]==3 && !p[5] && !p[6] && p[7]==11 &&
                        !p[8] && be16(p+9)==0x0104;
    if(!installer && !identity)return false;
    // Some searches use the normal wall address. Restrict it to the
    // exact identity read above. Do not infer registration from this.
    if(!installer)sam.search(now);
    sam.sawProbe=true;
    sam.source=src;
    ++sam.requests;
    const bool safe=setupSafe(m,linked);
    if(m.samSource || m.diagInUse)sam.last=S::Conflict;
    else if(fault)sam.last=S::Faulted;
    else if(src!=0x1f01 && src!=0x2001)sam.last=S::WrongSource;
    else if(!identity)sam.last=S::WrongQuery;
    else if(!linked)sam.last=S::NoLink;
    else if(!setupOpen)sam.last=S::Inhibited;
    else if(!safe)sam.last=S::BusDamage;
    else if(!prepared)sam.last=gap.warming || installing ? S::Warmup:S::NoGap;
    else {
      ++sam.accepted;
      sam.last=S::None;
      if(!installer){
        // Match the installer hold even if no 1Fxx traffic preceded it.
        installing=gap.discovery=true;
        discovery=gap.lastDiscovery=now;
        gap.reset(now);
      }
      setupOpen=prepared=false;
      initialSearch=true;
      profile=Accessory;next=0x3b02;
      return true;
    }
    return false;
  }
  // Called only after a complete local echo of a directed status reply.
  void statusEcho(uint32_t now) {
    if(profile!=Accessory || fault || installing || gap.discovery || gap.warming)return;
    sam.status(now);
    if(sam.live)initialSearch=false;
  }
  // Abandon a provisional identity with no follow-up. A later installer
  // request must earn a new preflight. Never replay the previous answer.
  bool abandonSearch(const Monitor &m,uint32_t now) {
    if(!initialSearch || profile!=Accessory || fault || installing || gap.discovery ||
       now-discovery<300000u || busy() || pending || answer.n || armed || tx.rows ||
       m.partial() || m.samSource || m.diagInUse)return false;
    sam.last=SamSetup::NoStatus;
    stop(Healthy);
    gap.reset(now);
    return true;
  }
  bool start(Profile p,const Monitor &m,uint32_t now) {
    if(profile!=Listen || fault!=Healthy || installing || (p!=Telemetry && p!=Accessory) ||
       m.samSource || m.diagInUse || (p==Telemetry && m.samTarget) || gap.warming || gap.completed<3 ||
       !m.obs.demandTime.fresh(now) || !m.obs.feedbackTime.fresh(now)) return false;
    setupOpen=prepared=initialSearch=false;
    profile=p; next=p==Telemetry?0x3107:0x3b02;
    return true;
  }
  Preview current(uint32_t now) const {return plan.current(now);}
  bool eligible(uint32_t now) const {
#ifdef NORMAL_CONTROLS
    return writeEvidence(now) && !busy() && !pending && !answer.n;
#elif defined(SUPERVISED_HEAT_TEST)
    (void)now; return false; // The test image cannot grant general writes.
#else
    return profile==Accessory && !fault && !installing && !gap.warming && identified &&
      pushed.fresh(now) && plan.recent(now) && !busy() && !pending && !answer.n;
#endif
  }
  bool allow(uint32_t now,Policy policy) {
#ifdef NORMAL_CONTROLS
    policy=operating;
#endif
    if(!eligible(now) || armed) return false;
    auto v=current(now);
    if(!project(v,policy,0x201,0x12,centiC(v.heat)).ok) return false;
    limits=policy; grant=now; armed=true; baseline=v;
    return true;
  }
  bool unchanged(uint32_t now) const {
    auto v=current(now);
    return v.ok && v.heat==baseline.heat && v.cool==baseline.cool &&
      v.mode==baseline.mode && v.fan==baseline.fan;
  }
  bool queue(uint32_t now,ControlRequest r) {
    if(!armed) return false;
    armed=false;
#if defined(NORMAL_CONTROLS) && !defined(WALL_FAN_CONTROL)
    if(r.cluster!=0x201) return reject(now,r,"cluster");
#endif
    auto proposed=project(baseline,limits,r.cluster,r.attribute,r.value);
    if(profile!=Accessory || fault || installing || gap.warming) return reject(now,r,"inactive");
    if(busy() || pending || answer.n) return reject(now,r,"bus-busy");
    if(!plan.recent(now) || !writeEvidence(now)) return reject(now,r,"wall-data");
    if(now-grant>=60000) return reject(now,r,"expired");
    if(!unchanged(now)) return reject(now,r,"wall-changed");
    if(!proposed.ok) return reject(now,r,"policy");
#ifdef SUPERVISED_HEAT_TEST
    if(r.cluster!=0x201 || r.attribute!=0x12 || proposed.heat!=testTarget ||
       proposed.cool!=78 || proposed.mode || proposed.fan) {++blocked;return false;}
#endif
#ifdef LATEST_TARGET
    follow=false;
#endif
    command=r; requested=now; phase=Queued; return true;
  }
#ifdef LATEST_TARGET
  // Under the stack lock, coalesce again if the bus has not yet opened.
  // The original five-second grant window never extends.
  void replaceUnsent(uint32_t now) {
    if(phase!=Queued || pending || tx.rows || latest.state!=LatestTarget::Pending)return;
    ControlRequest r{};
    if(!latest.pull(now,r))return;
    const auto goal=project(baseline,limits,r.cluster,r.attribute,r.value);
    if(!goal.ok || !unchanged(now) || !writeEvidence(now)) {
      phase=Rest;reject(now,r,"wall-changed");return;
    }
    ++coalesced;
    if(LatestTarget::same(goal,baseline)) {
      phase=Rest;command={};return;
    }
    command=r;follow=true;followAt=latest.since;
    latest.begin(baseline,limits,command);
  }
  // Called only under the stack lock with a fresh single-use grant.
  bool promote(uint32_t now) {
    if(phase!=Done || !armed || !eligible(now)) {latest.cancel();return false;}
    ControlRequest r{};
    if(!latest.consume(baseline,limits,now,r))return false;
    if(!queue(now,r))return false;
    follow=true;followAt=latest.since;
    ++latest.advanced;
    latest.begin(baseline,limits,r);
    return true;
  }
#endif
  // A solicited answer may only address the originator of that exact request.
  void respond(uint16_t src,uint16_t reg,const uint8_t *p,uint32_t now) {
    uint8_t body[150]={};
    size_t n=0;
    if(answer.n) {interfered(DuplicateReply);return;}
    if(p[7]==12) {
      if(src!=0x2001 || p[4]<=3 || p[4]>153) return;
      n=p[4]-3;
      if(reg==0x3b02 || reg==0x3b03) {
#ifdef LATEST_TARGET
        latest.cancel();
#endif
#if defined(SUPERVISED_HEAT_TEST) || defined(NORMAL_CONTROLS)
        clearProof();
#endif
        if(!plan.ingest(p,p[4]+10,now)) {stop(BadRow);return;}
        pushed={now,true};
      } else if(!((reg==0x3b05 && n==11) || (reg==0x3b06 && n==52) ||
                  (reg==0x3b0e && n==1))) return;
      memcpy(body,p+11,n);
    } else if(p[7]==11 && p[4]==3) {
      switch(reg) {
        case 0x0104:
          memcpy(body,"SYSTEM ACCESS MODULE",20); memcpy(body+48,"1.0-test",8);
          memcpy(body+64,"ZB-C6-TEST",10); memcpy(body+96,"ZBC6-SINGLE-01",14);
          n=120; break;
        case 0x030d: n=7; break;
        case 0x040e: memcpy(body,"P3534315",8); body[16]=2; n=17; break;
        case 0x0420: {
          constexpr uint8_t cfg[]={0,0,115,255,255,87,255,87,0,255,255,3,24,84,24,106,84,84,0,0};
          memcpy(body,cfg,sizeof cfg); n=sizeof cfg; break;
        }
        case 0x3b02: case 0x3b03: {
          bool sys=reg==0x3b02;
          if(plan.copyRow(sys,body,now)) {
            n=sys?29:150;
            // The wall can pull the proposed values after a notification.
            if(phase>=Notify && phase<=Verifying && tx.rows) {
              if(sys && tx.rows==2) body[22]=tx.system[22];
              if(!sys) {body[3]=tx.zones[3];body[12]=tx.zones[12];body[20]=tx.zones[20];}
            }
          }
          break;
        }
        default: break;
      }
    } else return;
    replyAt=now;
    if(!n) {body[0]=4;answer.make(src,0x9201,21,reg,body,1);}
    else answer.make(src,0x9201,6,reg,body,n);
  }
  // Called only for complete, CRC-checked frames.
  void observe(const uint8_t *p,uint32_t now) {
#ifdef LATEST_TARGET
    identityAck=false; // A further frame before defer() cancels the exception.
    if(overlapRows.due)overlapRows={}; // Another frame in this drain.
#endif
    gap.observe(p,now);
    auto src=be16(p+2),dst=be16(p);
    if(src==0x2001 && !p[5] && !p[6] && p[4]>=3 && !p[8]) {
      auto reg=be16(p+9);
      if(dst==0xf1f1 && p[7]==12 && (reg==0x3b02 || reg==0x3b03)) ++broadcasts;
      if(dst==0x9201 && p[7]==12) {
        lastUpdate=reg;
        if(reg==0x3b02 || reg==0x3b03) ++wallPushes;
        else ++otherWrites;
      }
      if(dst==0x9201 && p[7]==11 && p[4]==3) {
        lastQuery=reg;
        if(reg==0x0104) ++identityQueries;
        if(reg==0x030d) ++statusQueries;
      }
    }
    if((src>>8)==0x1f || (dst>>8)==0x1f) {
      installing=true;discovery=now;armed=false;
      if(busy() || pending) {interfered(DiscoveryDuringRequest);return;}
    }
    if(profile==Listen) return;
    if(initialSearch && !answer.n && ((src>>8)==0x1f && src!=0x1f01) && dst==0x9201){
      sam.source=src;sam.last=SamSetup::WrongSource;return;
    }
    if(Monitor::sam(src)) {stop(AddressBusy);return;}
    // Discard at most one matching late poll answer during the quiet
    // interval. Never interpret it as fresh evidence or a write ACK.
    if(lateRow && now-lateSince>=8000u)lateRow=0;
    if(lateRow && !busy() && !pending && !answer.n && src==0x2001 && dst==0x9201 &&
       p[7]==6 && !p[5] && !p[6] && !p[8] && p[4]==(lateRow==0x3b02?32:153) &&
       be16(p+9)==lateRow) {
      lateRow=0;++lateIgnored;return;
    }
    if(answer.n) {
#ifdef NORMAL_CONTROLS
      // Save metadata before stop() clears the in-flight transaction.
      droppedRow=answer.n>=13?be16(answer.b+9):0;
      droppedPhase=unsigned(phase);followingFn=p[7];
      followingSrc=src;followingDst=dst;overlapMs=now-replyAt;
      followingRow=p[4]>=3 && !p[8]?be16(p+9):0;
      const bool knownReply=answer.n>=13 && answer.b[7]==6 &&
        be16(answer.b)==0x2001 && be16(answer.b+2)==0x9201 &&
        (droppedRow==0x0104 || droppedRow==0x030d || droppedRow==0x3b02 ||
         droppedRow==0x3b03 || droppedRow==0x3b0e);
      const bool ordinary=!p[5] && !p[6] && (
        (src==0x2001 && dst==0x4001 && followingRow && (p[7]==11 || p[7]==12)) ||
        (src==0x4001 && dst==0x2001 && followingRow && p[7]==6) ||
        (src==0x2001 && dst==0x9201 && (
          (p[7]==11 && p[4]==3 && (followingRow==0x0104 || followingRow==0x030d ||
           followingRow==0x3b02 || followingRow==0x3b03)) ||
          (p[7]==12 && followingRow==0x3b0e && p[4]==4) ||
          (p[7]==6 && phase==Notify && pending==0x3b03 && p[4]==1 && !p[8]))));
      simpleOverlap=knownReply && ordinary && !tx.rows &&
        (dst==0x4001 || src==0x4001 || (dst==0x9201 && p[7]==11));
      // Discard a single zone proposal. Never continue it or assume
      // the wall accepted it. Multi-frame mode changes remain interlocked.
      interruptedTarget=profile==Accessory && !fault && !installing && knownReply &&
        ordinary && tx.rows==1 &&
        ((command.cluster==0x201 && (command.attribute==0x11 || command.attribute==0x12))
#ifdef WALL_FAN_CONTROL
         || (command.cluster==0x202 && command.attribute==0 && tx.zones[2]==1)
#endif
        ) &&
        (phase==Notify || phase==VerifyDue || phase==Verifying);
#endif
#ifdef LATEST_TARGET
      followingLength=p[4];
      followingZeroAck=p[7]==6 && !p[5] && !p[6] && p[4]==1 && !p[8];
      if(knownReply && droppedRow==0x0104 && answer.n==133 && overlapMs<=15 &&
         src==0x4001 && dst==0x2001 && followingZeroAck && !pending && established(now)){
        interfered(FrameBeforeReply);
        identityAck=true;
        return;
      }
      // Only the two observed, complete furnace-to-wall signatures.
      // A valid peer reply is never a reply to our own read or write.
      const bool preserve=simpleOverlap && src==0x4001 && dst==0x2001 &&
        ((droppedRow==0x030d && answer.n==20 && followingRow==0x030d && p[4]==10) ||
         (droppedRow==0x0104 && answer.n==133 && followingRow==0x030a && p[4]==17)) &&
        !busy() && !pending && !lateRow && !polls.rebuilding && !awaitingStatus &&
        !gap.discovery && overlapMs<=15 && writeEvidence(now) &&
        (next==0x3b02 || (next==0x3b03 && systemRead.valid && now-systemRead.time<25000));
      if(preserve){
        const OverlapRows saved{plan,systemRead,pair,contact,stable,lastPoll,next};
        interfered(FrameBeforeReply);
        overlapRows=saved;
        return;
      }
#endif
      interfered(FrameBeforeReply);
      if(Monitor::sam(dst) && (src!=0x2001 || dst!=0x9201 || p[5] || p[6] ||
         p[7]!=11 || p[4]!=3 || p[8] || (be16(p+9)!=0x0104 && be16(p+9)!=0x030d)))
        missedPoll=false;
      return;
    }
    if(!Monitor::sam(dst)) return;
    // Ignore identity probes for the other address. Any response still stops us.
    if(profile==Accessory && dst==0x9301 && !busy() && !pending && !armed &&
       (src==0x2001 || (src>>8)==0x1f) && !p[5] && !p[6] && p[7]==11 &&
       p[4]==3 && !p[8] && be16(p+9)==0x0104) return;
    if(p[5] || p[6] || dst!=(profile==Accessory?0x9201:0x9301) ||
       (src!=0x2001 && (src>>8)!=0x1f)) {stop(AddressBusy);return;}
    if(p[7]==21) {stop(Refused);return;}
    uint16_t reg=p[4]>=3 && !p[8]?be16(p+9):0;
    if(profile==Accessory && reg && (p[7]==11 || p[7]==12)) {
      respond(src,reg,p,now);
      // A previously registered wall can resume status queries without a new
      // installation. Repeated, directed exchanges allow polling only.
      if(src==0x2001 && answer.n && answer.b[7]==6 && !installing &&
         (!contact.valid || now-contact.time>=1000)){
        if(!contact.fresh(now)) addressed=0;
        if(addressed<2) ++addressed;
        contact={now,true};
        // An identity exchange by itself cannot authorize active reads.
        // Only completed status echoes can release initialSearch.
      }
      return;
    }
    // RX is drained before tick(). An exact but overdue routine reply
    // belongs to the timeout path, never to the next sample.
    if(profile==Accessory && !busy() && pending && now-sentAt>=600 &&
       p[7]==6 && src==0x2001 && reg==pending &&
       ((reg==0x3b02 && p[4]==32) || (reg==0x3b03 && p[4]==153)))return;
    if(p[7]!=6 || src!=0x2001 || !pending || now-sentAt>=600) {interfered(UnexpectedResponse);return;}
    if(phase==Notify || phase==ModeSent) {
      if(p[4]!=1 || p[8]) {stop(BadRow);return;}
      phase=(phase==Notify && tx.rows==2)?ModeDue:VerifyDue;
    } else {
      if(reg!=pending) {stop(BadRow);return;}
      if(profile==Telemetry) {
        DirectFields f;
        f.active=reg==0x3107?1:2;
        f.kept=f.active==1?32:96;
        if(p[4]!=f.kept+3) {stop(BadRow);return;}
        f.outcome=Outcome::Received;
        memcpy(f.data,p+11,f.kept);
        direct.accept(f,now);
        if(!(f.active==1?direct.zone:direct.lower).stamp.valid) {stop(BadRow);return;}
        next=f.active==1?0x4903:0x3107;
      } else {
#ifdef NORMAL_CONTROLS
        if(phase==Verifying && checkedOther) {
          // A valid wall snapshot can still be the old setting. Allow one
          // additional *read* of both rows, never retransmit the command.
          auto check=plan;
          check.cancelExpectation();
          if(!check.ingest(p,p[4]+10,now)) {stop(BadRow);return;}
          auto v=check.current(now);
          lastSeen=v;
          lastWanted=project(baseline,limits,command.cluster,command.attribute,command.value);
          if(v.ok && v.heat==baseline.heat && v.cool==baseline.cool &&
             v.mode==baseline.mode && v.fan==baseline.fan) {
            lastReply=pending;pending=0;
            if(!settling){
              settling=true;checkedOther=false;phase=VerifyDue;
              return;
            }
            // The thermostat kept exactly its prior state twice. Discard
            // the proposal and require two new matching cycles to rearm.
            ++declined;clearProof();plan=check;tx={};phase=Rest;next=0x3b02;
            return;
          }
        }
#endif
        if(!plan.ingest(p,p[4]+10,now)) {stop(BadRow);return;}
        next=reg==0x3b02?0x3b03:0x3b02;
#if defined(SUPERVISED_HEAT_TEST) || defined(NORMAL_CONTROLS)
        if(!busy()) polled(reg,now);
#endif
        if(phase==Verifying) {
#ifdef NORMAL_CONTROLS
          // Check both rows, reading the affected one last. A mode transaction
          // has two write frames but counts as one verified change.
          if(!checkedOther) {
            checkedOther=true;phase=VerifyDue;lastReply=pending;pending=0;return;
          }
#endif
          auto v=plan.current(now);
          auto want=project(baseline,limits,command.cluster,command.attribute,command.value);
          if(!v.ok || !want.ok || v.heat!=want.heat || v.cool!=want.cool ||
             v.mode!=want.mode || v.fan!=want.fan) {stop(Diverged);return;}
#ifdef NORMAL_CONTROLS
          // Independent readback agreed with the expected full state. No
          // command is retained for replay. Resume regular system/zone polls.
          pair={now,true};stable=v;pairs=2;systemRead={};next=0x3b02;
#endif
          phase=Done;tx={};++verified;
        }
      }
    }
    lastReply=pending;pending=0;
  }
  void tick(const Monitor &m,uint32_t now,bool joined) {
    // Invalidate a prepared invitation before refresh consumes RX damage.
    if(setupOpen)setupSafe(m,joined);
    if(sam.mode==SamSetup::Pending && sam.seenSearch && !sam.sawProbe &&
       now-sam.lastInstall>=3000u){
      sam.last=SamSetup::NoProbe;sam.sawProbe=true;
    }
    if(!joined || damaged(m)){
      sam.echoes=0;
      if(!joined)sam.live=false;
    }
    if(installing && now-discovery>=180000) installing=false;
    bool idleAccessory=false;
#if defined(DEVKIT_ROUTER) && !defined(DEVKIT_ROUTER_MIGRATION)
    const bool routine=profile==Accessory && joined && identified && !fault && !installing &&
      !gap.discovery && !m.samSource && !m.diagInUse && !answer.n && !tx.rows &&
      gap.invalid==m.rejected;
    idleAccessory=routine && !busy() && !pending;
#endif
#ifdef LATEST_TARGET
    if(!joined || installing || gap.discovery || m.diagInUse || m.samSource)
      identityAck=pollLoss=false;
    const bool routineRead=routine && !busy() && (pending==0x3b02 || pending==0x3b03);
    if(!routineRead)pollLoss=false;
    if(gap.crcErrors!=m.badCrc || gap.dropped!=m.discarded || gap.invalid!=m.rejected) {
      identityAck=false;
      // Capture the pre-loss proof before refresh() discards the window.
      // Count fragments of one run only, within 100 ms of a routine poll.
      const uint32_t runs=m.lossRuns-gap.runs;
      pollLoss=routineRead && now-sentAt<=100 &&
        gap.crcErrors==m.badCrc && gap.dropped!=m.discarded &&
        ((runs==1 && established(now) && (!gap.sawDamage || now-gap.dirty>=30000)) ||
         (!runs && pollLoss && gap.grouping && gap.warming));
    }
#endif
#ifdef P3C_VERIFY_RECOVERY
    const bool rejectedRow=gap.invalid!=m.rejected;
    // Only between acknowledged steps. No outstanding request, scheduled
    // response, discovery or unconfirmed registration may use this path.
    const bool modeWrite=tx.rows==2 && tx.zones[2]==16 &&
      command.cluster==0x201 && command.attribute==0x1c;
    const bool ackGap=profile==Accessory && joined && identified && !initialSearch &&
      sam.live && sam.mode==SamSetup::Registered && !fault && !installing &&
      !gap.discovery && !gap.warming && !pending && !answer.n && !lateRow &&
      ((phase==VerifyDue && (tx.rows==1 || modeWrite)) || (phase==ModeDue && modeWrite));
    // Only another fragment of this same loss can retain the short hold.
    const bool tail=profile==Listen && !fault && joined && gap.warming &&
      gap.wait==BusWindow::Short && gap.grouping && gap.runs==m.lossRuns;
    const bool shortCandidate=ackGap || tail;
#else
    constexpr bool shortCandidate=false;
#endif
    if(!gap.refresh(m,now,idleAccessory || shortCandidate)) {
      armed=false;
#ifdef LATEST_TARGET
      // Re-evaluate aggregate damage on every drain, including a trailing
      // fragment. A burst, an outstanding transaction or a rejected frame
      // cannot qualify. No authorization carries across the loss.
      const bool bounded=gap.runCrc ? gap.runBytes<=32 && gap.runCrc<=4 : gap.runBytes<=2;
#ifdef P3C_VERIFY_RECOVERY
      if(shortCandidate && (!bounded || gap.wait!=BusWindow::Short))gap.reset(now);
      if(tail && gap.wait==BusWindow::Short)return;
#endif
      const bool rebuild=idleAccessory && gap.wait==BusWindow::Short && bounded;
      // The shorter hold applies only to the same bounded loss as the
      // four-read rebuild. A trailing fragment can disqualify the run.
      if(gap.wait==BusWindow::Short)gap.hold=rebuild?5000u:BusWindow::brief;
      rebuildLeft=rebuild?4:0;
      if(rebuild)polls.rebuilding=true;
      else polls.interrupt();
#elif defined(DEVKIT_TRACE_RX)
      // Retain the full quiet period. Only speed up the four fresh reads
      // after an isolated tiny loss, never a retry of any prior command.
      rebuildLeft=idleAccessory && gap.wait==BusWindow::Short &&
        gap.runBytes<=2 && !gap.runCrc ? 4 : 0;
#endif
#if defined(DEVKIT_ROUTER) && !defined(DEVKIT_ROUTER_MIGRATION)
      // Cancel a proposal before dispatch. A routine read can finish or
      // time out under the normal deadline. Neither gets the short path.
      // Never relax an outstanding write, its verification or a SAM reply.
      if(routine && phase==Queued && !pending){
        reject(now,command,"rx-loss");command={};baseline={};phase=Rest;next=0x3b02;
      } else if(routine && !busy() && (pending==0x3b02 || pending==0x3b03)){
        clearProof();next=0x3b02;
      } else
#endif
      if(busy() || pending || answer.n) {
        interfered(WindowReset);
#ifdef P3C_VERIFY_RECOVERY
        // stop() has cancelled both the proposed setting and the unsent
        // second mode row. Eligibility must be rebuilt from wall reads.
        if(ackGap && modeWrite && gap.wait==BusWindow::Short)lostControl=true;
        if(rejectedRow){lostControl=false;rejectedAtStop=true;}
#endif
        return;
      }
      if(idleAccessory)next=0x3b02;
    }
#if defined(SUPERVISED_HEAT_TEST) || defined(NORMAL_CONTROLS)
    if(!joined || gap.warming || installing || (pair.valid && !pair.fresh(now))) clearProof();
#endif
#if defined(DEVKIT_TRACE_RX) && defined(NORMAL_CONTROLS)
    if(!joined || installing || gap.discovery || now-gap.dirty>35000 || busy() || pairs==2)
      rebuildLeft=0;
#endif
#ifdef LATEST_TARGET
    if(!joined || installing || gap.discovery || gap.warming)dropOverlap();
    if(awaitingStatus){
      if(!plan.recent(now) || !pair.valid || now-pair.time>=25000 ||
         pairs!=2 || !matches(current(now)))dropOverlap();
      else if(eligible(now)){
        awaitingStatus=false;++overlapReady;overlapReadyMs=now-keptAt;
      }
    }
    if(polls.rebuilding) {
      if(!joined || installing || gap.discovery || gap.wait!=BusWindow::Short ||
         busy() || now-gap.dirty>60000)polls.interrupt();
      else if(eligible(now))polls.restoredProof(now-gap.dirty,gap.runCrc!=0);
    }
#endif
    if(!joined || now-grant>=60000 || !unchanged(now) || !plan.recent(now) || !writeEvidence(now)) armed=false;
    if(busy() && !joined) {stop(RadioLost);return;}
    if(pending && now-sentAt>=600) {
      // Capture context before stop() discards it. Writes and verification
      // reads use these same registers but never run in Rest or Done.
      timeoutRow=pending;timeoutPhase=phase;
      missedRead=profile==Accessory && fault==Healthy && !installing &&
        (phase==Rest || phase==Done) && !tx.rows && !answer.n &&
        (pending==0x3b02 || pending==0x3b03);
#ifdef LATEST_TARGET
      const bool boundedLoss=missedRead && pollLoss && gap.warming && gap.grouping &&
        gap.runBytes && gap.runBytes<=13 && !gap.runCrc && now-sentAt<=700;
#endif
      stop(Timeout);
#ifdef LATEST_TARGET
      pollLoss=boundedLoss;
#endif
      return;
    }
#ifdef LATEST_TARGET
    if(phase==Queued && !pending && !tx.rows && now-requested>=5000u) {
      // Nothing reached the bus. Drop both intents but preserve a timely
      // addressed reply and the normal evidence/quiet-window checks.
      ++unsentExpired;latest.cancel();reject(now,command,"unsent-expired");
      phase=Rest;command={};baseline={};armed=false;follow=false;
    }
    if(answer.n && now-replyAt>15) {
      ++replyExpired;
      const auto row=answer.n>=13?be16(answer.b+9):0;
      if(profile==Accessory && !installing && !pending && !tx.rows &&
         (!busy() || phase==Queued) && be16(answer.b)==0x2001 && answer.b[7]==6 &&
         (row==0x0104 || row==0x030d)) {
        if(phase==Queued)reject(now,command,"reply-expired");
        phase=Rest;latest.cancel();answer={};armed=false;clearProof();next=0x3b02;
        rebuildLeft=0;polls.interrupt();
        gap.closed=false;return;
      }
    }
#endif
    if(answer.n && now-replyAt>15) {if(!dropUnsentIdentity())stop(Expired);return;}
    if(busy() && now-requested>=(phase==Queued?5000u:30000u)) {stop(Expired);return;}
    auto r=plan.poll(now);
    if(r==R::Mismatch || r==R::TimedOut) {stop(Diverged);return;}
    if(!pushed.fresh(now)) pushed.valid=false;
    for(auto *x:{&direct.zone,&direct.lower,&direct.upper})
      if(!x->stamp.fresh(now)) x->stamp.valid=false;
  }
  bool take(const Monitor &m,uint32_t now,uint32_t quiet,Packet &out) {
    out={};
    if(profile==Listen || fault || m.partial()) return false;
    if(answer.n) {
      if(now-replyAt>15 || quiet<2) return false;
      out=answer;answer={};++answers;
      if(be16(out.b+9)==0x0104 && out.b[7]==6) identified=true;
#if defined(SUPERVISED_HEAT_TEST) || defined(NORMAL_CONTROLS)
      if(be16(out.b)==0x2001 && be16(out.b+9)==0x030d && out.b[7]==6 && out.n==20 && !installing)
        statusReply={now,true};
#endif
      return true;
    }
    if(initialSearch || pending || installing || !gap.open(m,now,quiet)) return false;
    if(phase==Queued) {
#ifdef LATEST_TARGET
      if(latest.state==LatestTarget::Pending)return false;
      if(follow && (now-followAt>=LatestTarget::lifetime || latest.state==LatestTarget::Closed)){
        latest.cancel();phase=Rest;return reject(now,command,"cancelled");
      }
#endif
#ifdef NORMAL_CONTROLS
      if(now-requested<600) return false;
#endif
      const char *why=now-requested>=5000 || now-grant>=60000 ? "expired" :
        !plan.recent(now) || !writeEvidence(now) ? "wall-data" :
        !unchanged(now) ? "wall-changed" :
        plan.plan(now,limits,command,tx)!=R::Pending ? "plan" : nullptr;
      if(why){phase=Rest;return reject(now,command,why);}
      phase=Notify; pending=0x3b03;
#ifdef NORMAL_CONTROLS
      checkedOther=false;settling=false;
      systemRead={};pair={};pairs=0;
#endif
#ifdef SUPERVISED_HEAT_TEST
      if(tx.rows!=1 || tx.zones[2]!=4 || tx.zones[12]!=testTarget || tx.zones[20]!=78 || tx.zones[3]){
        stop(BadRow);return false;
      }
      clearProof();
#endif
#ifdef WALL_FAN_CONTROL
      if(command.cluster==0x202 && (tx.rows!=1 || tx.zones[2]!=1 ||
         tx.zones[3]!=(command.value==5?0:command.value) ||
         tx.zones[12]!=baseline.heat || tx.zones[20]!=baseline.cool)) {
        stop(BadRow);return false;
      }
#endif
      if(!out.make(0x2001,0x9201,12,pending,tx.zones,150)) {stop(BadRow);return false;}
      ++writes;
    } else if(phase==ModeDue) {
      if(tx.rows!=2 || now-sentAt<500) return false;
      if(plan.poll(now)!=R::Pending || !unchanged(now) || !plan.recent(now)) {stop(Diverged);return false;}
      phase=ModeSent;pending=0x3b02;
      if(!out.make(0x2001,0x9201,12,pending,tx.system,29)) {stop(BadRow);return false;}
      ++writes;
    } else {
      if(phase==VerifyDue) {
#ifdef NORMAL_CONTROLS
        if(now-sentAt<(checkedOther?1200u:(settling?6000u:tx.rows==2?9000u:5000u))) return false;
        phase=Verifying;pending=((tx.rows==2)==checkedOther)?0x3b02:0x3b03;
#else
#ifdef SUPERVISED_HEAT_TEST
        if(now-sentAt<6000) return false;
#else
        if(now-sentAt<2000) return false;
#endif
        phase=Verifying;pending=tx.rows==2?0x3b02:0x3b03;
#endif
      } else {
#ifdef LATEST_TARGET
        const unsigned spacing=pollSpacing(now);
        // Observe real openings just before the six-second catch-up limit.
        // This path counts a possible earlier read but never sends one.
        if(now-lastPoll>=5000 && now-lastPoll<6000 && catchUpDue(now) &&
           canPoll(now))polls.earlyOpening=true;
#else
        unsigned spacing=profile==Telemetry?25000u:8000u;
#ifdef DEVKIT_TRACE_RX
        if(rebuildLeft && rebuildLeft<4 && profile==Accessory)spacing=4000;
#endif
#endif
        if(busy() || (reads && now-lastPoll<spacing) ||
           (profile==Accessory && !canPoll(now))) return false;
#ifdef LATEST_TARGET
        if(profile==Accessory)polls.dispatched(now,next,reads?now-lastPoll:0,
                                               plan.rowAge(next,now),spacing==6000);
        if(rebuildLeft){
          --rebuildLeft;
          if(spacing<6000 && now-lastPoll<8000)++fastReads;
        }
#elif defined(DEVKIT_TRACE_RX)
        if(rebuildLeft){--rebuildLeft;if(spacing==4000)++fastReads;}
#endif
        pending=next;
#ifdef LATEST_TARGET
        pollLoss=false;
#endif
      }
      if(!out.make(0x2001,profile==Telemetry?0x9301:0x9201,11,pending)) {stop(BadRow);return false;}
      lastPoll=now;++reads;
    }
    gap.closed=false;sentAt=now;
    return true;
  }
};
}

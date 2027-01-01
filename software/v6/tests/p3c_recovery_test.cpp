#define P3C_FAULT_TELEMETRY
#define P3C_VERIFY_RECOVERY
#define P3C
#define AUTO_RESUME
#define NORMAL_CONTROLS
#define EDGE_DIAGNOSTICS
#define DEVKIT_ROUTER
#define DEVKIT_TRACE_RX
#define WALL_FAN_CONTROL
#include "bridge_test.cpp"
#include "../firmware/ThermostatBus/AutoResume.h"
#include "../firmware/ThermostatBus/P3cRecovery.h"
#include "../firmware/ThermostatBus/EdgeDiagnostics.h"
using Watch=p3c::Recovery;

static Rig startWrite(ControlRequest request){
  Rig q;
  assert(q.b.start(Bridge::Accessory,q.m,q.t));
  for (int i=0;i<4;++i) {
    q.t+=8000;
    q.rx(0x2001,0x9201,11,i?0x030d:0x0104);
    q.t+=4;assert(q.take());
    if(i)q.b.statusEcho(q.t);
    q.rx(0x2001,0x4001,12,0x0305,12);q.gap();
    const int reg=i%2?0x3b03:0x3b02;
    assert(q.take() && q.out.b[7]==11 && be16(q.out.b+9)==reg);
    q.t+=44;q.rx(0x2001,0x9201,6,reg,i%2?150:29,71,78);
  }
  assert(q.b.sam.live && q.b.allow(q.t,Bridge::operating) && q.b.queue(q.t,request));
  q.t+=800;q.gap();
  assert(q.take() && q.out.b[7]==12);
  return q;
}
static Rig startLow(){
  auto q=startWrite({0x202,0,1});
  assert(q.out.b[13]==1 && q.out.b[14]==1);
  assert(q.out.b[23]==71 && q.out.b[31]==78);

  return q;
}

static void exchange(Rig &q) {
  q.rx(0x2001,0x4001,12,0x0305,12);q.gap();
}
static void recover(Rig q){
  AccessoryBoot boot;boot.started=true;
  PollRecovery cooldown;
  Watch w;w.notice(q.b,q.t);
  assert(w.observing && w.record && q.b.lostControl);
  assert((w.history&15)==Watch::Watching && (w.history>>12)==q.b.stopFault);
  Watch legacy;
  legacy.saved=(uint64_t(780)<<32)|0x508;
  legacy.importLegacy();
  assert(legacy.history==0x8500 && legacy.routed(Watch::TimedRestart)==0x8502);
  const auto v=edge_diag::withHistory(edge_diag::encode(q.m,0,edge_diag::Starting),legacy.history);
  assert(v.length==32 && !strncmp(v.text,"B2",2) && !strcmp(v.text+28,"8500"));
  assert(Watch::pack(2,5,3,Watch::TimedRestart)==0x2532);
  assert(Watch::pack(9,1,3,Watch::Backoff)==0x9101);
  assert(Watch::pack(0,0,0,Watch::Backoff)==0);
  assert(cooldown.defer(q.b,q.m,boot,q.t,1234));
  assert(cooldown.uncertainControls==1 && cooldown.interval==66234 && !boot.started);
  assert(!q.b.fault && !q.b.armed && !q.b.command.cluster && !q.b.plan.recent(q.t));
  assert(!q.b.tx.rows && !q.b.pairs && !q.b.pending && !q.b.identified);
  assert(w.step(q.b,q.m,q.t,true,0,true)==Watch::None);
  assert(w.step(q.b,q.m,q.t,true,81,true)==Watch::Save);
  w.record=0;
  q.t+=250;q.rx(0x2001,0x9201,6,0x3b03,150,71,78,0,1);
  assert(!q.take() && !q.b.current(q.t).ok);
  q.t+=cooldown.interval;
  for(int i=0;i<3;i++)exchange(q);
  assert(!boot.resume(q.b,q.m,q.t,81,true));
  for(int i=0;i<2;i++){
    q.t+=2000;q.rx(0x2001,0x9201,11,0x030d);
    boot.observe(q.t,!q.b.gap.warming);q.gap();
  }
  assert(!boot.resume(q.b,q.m,q.t,81,false));
  assert(boot.resume(q.b,q.m,q.t,81,true));
  for(int i=0;i<4;i++){
    q.t+=8000;q.rx(0x2001,0x9201,11,i?0x030d:0x0104);
    q.t+=4;assert(q.take() && q.out.b[7]==6);
    exchange(q);assert(q.take() && q.out.b[7]==11);
    q.t+=44;q.rx(0x2001,0x9201,6,i%2?0x3b03:0x3b02,i%2?150:29,71,78,0,1);
    assert(q.b.eligible(q.t)==(i==3));
  }
  assert(q.b.writes==1 && !q.b.verified && q.b.current(q.t).fan==1);
  assert(w.step(q.b,q.m,q.t,true,0,false)==Watch::None && !w.observing);
}
static void restart(Rig q){
  q.t=0xffff0000u;
  q.b.stop(Bridge::Timeout);
  Watch w;w.notice(q.b,q.t);w.record=0;
  q.t+=Watch::restartMs-1000;
  for(int i=0;i<3;i++)exchange(q);
  assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::None);
  q.t+=1000;exchange(q);
  assert(w.step(q.b,q.m,q.t,false,81,false)==Watch::None);
  assert(w.step(q.b,q.m,q.t,true,79,false)==Watch::None);
  assert(w.step(q.b,q.m,q.t,true,81,true)==Watch::None);
  q.m.samSource=true;assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::None);
  q.m.samSource=false;w.stored=false;assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::None);
  w.stored=true;assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::Restart);
  w.spent=true;assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::None);
  for(auto f:{Bridge::AddressBusy,Bridge::Transport,Bridge::Diverged,Bridge::Refused,Bridge::BadRow,Bridge::Interference}){
    q.b.fault=f;q.b.interference=Bridge::EchoMismatch;w.spent=false;
    assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::None);
  }
  puts("PASS five-minute guard, time wrap, persistent restart limit, busy bus and unsafe faults");
}
static void noise(Rig &q,int n=1){
  while(n--)q.m.push(0,q.t);
  q.m.gap(q.t);
  q.b.tick(q.m,q.t,true);
}
static void postAck(bool mode,int actualHeat,unsigned jitter,bool crcLoss){
  auto q=startWrite(mode?ControlRequest{0x201,0x1c,1}:ControlRequest{0x201,0x12,centiC(70)});
  assert(q.out.b[13]==(mode?16:4) && q.out.b[23]==(mode?71:70));
  q.ack();
  assert(q.b.phase==(mode?Bridge::ModeDue:Bridge::VerifyDue));
  const auto at=q.t;
  if(crcLoss){
    // A corrupted 13-byte frame, split across two receiver drains.
    uint8_t bytes[]={0x40,1,0x20,1,3,0,0,11,0,3,0x16,0,0};
    assert(crc(bytes,sizeof bytes)!=0);
    for(auto c:bytes)q.m.push(c,q.t);
    q.b.tick(q.m,q.t,true);
    assert(q.m.badCrc && q.m.partial());
  }else noise(q);
  Watch w;w.notice(q.b,q.t);
  assert(w.history==(mode?0x2353:0x2553));
  AccessoryBoot boot;boot.started=true;PollRecovery cd;
  assert(cd.defer(q.b,q.m,boot,q.t,jitter));
  assert(cd.shortControls==1 && cd.interval==5000+jitter && cd.fullWaits()==0);
  if(crcLoss){q.t+=5;q.m.gap(q.t);q.b.tick(q.m,q.t,true);}
  assert(!q.b.fault && !q.b.tx.rows && !q.b.command.cluster && !q.b.pending);
  assert(!q.b.sam.live && !q.b.current(q.t).ok && !q.b.armed && !q.b.identified);
  assert(q.b.gap.hold==cd.interval && q.b.gap.completed==0);
  const auto end=q.t+cd.interval;
  for(int i=0;i<3;i++)exchange(q);
  q.t=end-1;q.b.tick(q.m,q.t,true);
  assert(q.b.gap.warming && !q.take() && !q.b.eligible(q.t));
  q.t=end;exchange(q);
  assert(!cd.waiting(q.t) && !q.b.gap.warming && !boot.resume(q.b,q.m,q.t,81,true));
  for(int i=0;i<2;++i){
    q.t+=1100;q.rx(0x2001,0x9201,11,0x030d);
    boot.observe(q.t,!q.b.gap.warming);exchange(q);
    assert(!q.take() && !boot.resume(q.b,q.m,q.t,79,true));
    if(!i)assert(!boot.resume(q.b,q.m,q.t,81,true));
  }
  assert(!boot.resume(q.b,q.m,q.t,81,false));
  assert(boot.resume(q.b,q.m,q.t,81,true));
  for(int i=0;i<4;++i){
    q.t+=i?(crcLoss?4000:3000):1000;
    q.rx(0x2001,0x9201,11,i?0x030d:0x0104);q.t+=4;
    assert(q.take() && q.out.b[7]==6);
    if(i)q.b.statusEcho(q.t);
    exchange(q);assert(q.take() && q.out.b[7]==11);
    const int reg=i%2?0x3b03:0x3b02;
    assert(be16(q.out.b+9)==reg);
    q.t+=44;q.rx(0x2001,0x9201,6,reg,i%2?150:29,actualHeat,78);
    assert(q.b.eligible(q.t)==(i==3));
  }
  assert(q.b.current(q.t).heat==actualHeat && q.b.current(q.t).mode==0);
  assert(q.b.writes==1 && !q.b.verified && q.b.sam.live && q.b.fastReads==3);
  assert(q.b.allow(q.t,Bridge::operating));
  assert(edge_diag::status(q.b,q.t,true,false,false)==edge_diag::Ready);
  printf("PASS P%d heat=%d wait=%u ms ready=%u ms, fresh wall values, no replay\n",
    mode?3:5,actualHeat,cd.events[0].wait,q.t-at);
}
static void fallback(){
  auto seed=startLow();seed.ack();
  for(int i=0;i<7;++i){
    auto q=seed;AccessoryBoot boot;boot.started=true;PollRecovery cd;
    if(i==0)q.b.sam.live=false;
    if(i==1)q.b.gap.sawDamage=true,q.b.gap.dirty=q.t-1000;
    if(i==2)cd.count=cd.burst=1,cd.activeSince=q.t-1000;
    if(i==3)q.b.gap.completed=2;
    noise(q,i==4?3:1);
    assert(cd.defer(q.b,q.m,boot,q.t,0));
    if(i<5)assert(!cd.shortControls && cd.interval>=(i==2?120000u:65000u));
    else {
      assert(cd.shortControls==1);
      if(i==5)exchange(q);
      q.t+=5;noise(q,i==5?1:2);
      assert(q.b.gap.hold>=60000 && !q.b.rebuildLeft);
    }
  }
  auto q=startLow();noise(q);
  AccessoryBoot boot;boot.started=true;PollRecovery cd;
  assert(cd.defer(q.b,q.m,boot,q.t,0) && cd.interval>=65000);
  puts("PASS partial, repeated, oversized, unregistered, missing ACK and insufficient clean traffic");
}
int main(){
  postAck(false,70,0,false);
  postAck(false,71,3000,true);
  postAck(true,71,1200,false);
  fallback();
  auto seed=startLow();
  restart(seed);
  // Reproduce the saved F8 P5 and confirm the reason survives restart encoding.
  auto expired=seed;expired.ack();
  expired.t+=3500;expired.rx(0x2001,0x9201,11,0x030d);
  expired.t+=16;expired.b.tick(expired.m,expired.t,true);
  Watch history;history.notice(expired.b,expired.t);
  assert(history.history==0x8503 && history.observing && !expired.b.lostControl);
  expired.t+=Watch::restartMs;
  for(int i=0;i<3;i++)exchange(expired);
  assert(history.step(expired.b,expired.m,expired.t,true,81,false)==Watch::Restart);
  auto data=edge_diag::withHistory(edge_diag::encode(expired.m,expired.t,edge_diag::Ready),
                                   history.routed(Watch::TimedRestart));
  assert(!strcmp(data.text+28,"8502") && expired.b.writes==1);
  puts("PASS expired directed reply at verification, F8 P5 and five-minute restart record");
  for(int path=0;path<5;path++){
    auto q=seed;
    if(path==4){q.t+=601;q.b.tick(q.m,q.t,true);recover(q);continue;}
    q.ack();
    for(int i=0;i<2;i++){
      q.t+=i?1300:5100;exchange(q);
      assert(q.take() && q.out.b[7]==11);
      if(i==path){q.t+=601;q.b.tick(q.m,q.t,true);break;}
      if(path==2){++q.m.badCrc;q.b.tick(q.m,q.t,true);break;}
      q.t+=44;q.rx(0x2001,0x9201,6,i?0x3b03:0x3b02,i?150:29,71,78,0,1);
    }
    if(path==3) {
      assert(q.b.verified==1 && !q.b.fault && q.b.writes==1);
      Watch w;w.spent=true;exchange(q);
      assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::None && w.healthy);
      w.healthySince=q.t-Watch::healthyMs;
      assert(w.step(q.b,q.m,q.t,true,81,false)==Watch::Rearm);
    } else recover(q);
  }
  auto rejected=seed;rejected.ack();++rejected.m.rejected;rejected.b.tick(rejected.m,rejected.t,true);
  assert(!rejected.b.lostControl && rejected.b.fault==Bridge::Interference && !Watch::transient(rejected.b));
  auto collision=seed;collision.b.interfered(Bridge::EchoMismatch);
  assert(!collision.b.lostControl && !Watch::transient(collision.b));
  puts("PASS fan ACK loss, both verification timeouts, CRC, late data, fresh pairs and no replay");
}

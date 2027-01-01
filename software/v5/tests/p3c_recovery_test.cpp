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

static Rig startLow(){
  Rig q;
  assert(q.b.start(Bridge::Accessory,q.m,q.t));
  for (int i=0;i<4;++i) {
    q.t+=8000;
    q.rx(0x2001,0x9201,11,i?0x030d:0x0104);
    q.t+=4;assert(q.take());
    q.rx(0x2001,0x4001,12,0x0305,12);q.gap();
    const int reg=i%2?0x3b03:0x3b02;
    assert(q.take() && q.out.b[7]==11 && be16(q.out.b+9)==reg);
    q.t+=44;q.rx(0x2001,0x9201,6,reg,i%2?150:29,71,78);
  }
  assert(q.b.allow(q.t,Bridge::operating) && q.b.queue(q.t,{0x202,0,1}));
  q.t+=800;q.gap();
  assert(q.take() && q.out.b[7]==12 && q.out.b[13]==1 && q.out.b[14]==1);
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
int main(){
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

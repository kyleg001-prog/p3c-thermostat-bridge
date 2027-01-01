#define P3C
#define NORMAL_CONTROLS
#define AUTO_RESUME
#include "bridge_test.cpp"
#include "../firmware/ThermostatBus/P3cBoard.h"
#include "../firmware/ThermostatBus/AutoResume.h"
#include "read_timeout_recovery.h"

static void verifyEcho(const Packet &p) {
  Echo e;
  assert(p.n && crc(p.b,p.n)==0);
  e.expect(p,0xfffffff0u);
  for(unsigned i=0;i<p.n;i++)
    assert(e.feed(p.b[i],0xfffffff0u+i/3)==Echo::Absorb);
  assert(!e.sent.n && e.feed(0x20,60)==Echo::Forward);
  e.expect(p,1000);
  assert(!e.missed(1100) && e.missed(1101));
  for(unsigned i=0;i<p.n;i++){
    e.expect(p,1000);
    for(unsigned j=0;j<i;j++)assert(e.feed(p.b[j],1010)==Echo::Absorb);
    assert(e.feed(p.b[i]^1,1020)==Echo::Collision && !e.sent.n);
  }
}
int main(){
  using C=p3c::Commission;
  static_assert(p3c::tx==0 && p3c::rx==1 && p3c::request==2 && p3c::flashBytes==8388608);
  for(unsigned ch=0;ch<=32;++ch){
    const bool ok=ch>=11 && ch<=26;
    C first,known{true,false};
    assert(first.init(true,true,false,0)==C::Pair);
    assert(first.paired(true,false,true,ch)==ok);
    assert((known.init(true,false,true,ch)==C::Connected)==ok);
    assert(confirmedSteering(true,false,true,ch)==ok);
  }
  assert(!bridge_radio::valid(255));
  C c;
  assert(c.init(false,true,false,0)==C::Stop);
  assert(!c.paired(true,false,true,14));
  assert(c.init(true,true,false,0)==C::Pair);
  assert(c.init(true,true,false,0)==C::Stop);
  assert(!c.paired(false,false,true,14) && !c.paired(true,false,true,27));
  assert(!c.paired(true,true,true,14) && !c.paired(true,false,false,14));
  assert(c.paired(true,false,true,14));
  C saved{true,false};
  assert(saved.init(true,true,false,0)==C::Stop);
  assert(saved.init(false,false,false,0)==C::RetrySaved);
  assert(saved.init(true,false,false,14)==C::RetrySaved);
  assert(saved.init(true,false,true,27)==C::Stop);
  assert(saved.init(true,false,true,14)==C::Connected && !saved.attempted);
  C stored;
  assert(stored.init(true,false,true,14)==C::Connected && !stored.attempted);

  Rig q;
  AccessoryBoot boot;
  for(int i=0;i<2;i++){
    q.t+=3000;
    q.rx(0x2001,0x9201,11,0x030d);
    assert(q.b.statusQueries==unsigned(i+1));
    boot.observe(q.t,true);
    q.gap();
    assert(!boot.resume(q.b,q.m,q.t,81,false));
  }
  assert(boot.resume(q.b,q.m,q.t,81,true));
  repeatedReadTimeouts(q);
  assert(!q.take() && !q.b.eligible(q.t));
  {
    auto r=q;auto bootCopy=boot;PollRecovery delay;
    r.rx(0x2001,0x9201,11,0x0104);r.t+=4;
    assert(r.b.take(r.m,r.t,4,r.out));verifyEcho(r.out);
    r.gap();assert(r.take() && r.out.b[7]==11);verifyEcho(r.out);
    r.t+=600;r.b.tick(r.m,r.t,true);
    assert(r.b.missedRead && r.b.timeoutPhase==Bridge::Rest && r.b.timeoutRow==0x3b02);
    assert(delay.defer(r.b,r.m,bootCopy,r.t,15000) && !delay.interval && bootCopy.started);
    assert(!r.take() && !r.b.eligible(r.t) && !r.b.writes);
    puts("PASS P3c ordinary read timeout enters guarded recovery");
  }
  {
    auto run=q;
    auto start=boot;
    PollRecovery backoff;
    for(unsigned attempt=0;attempt<5;++attempt) {
      run.rx(0x2001,0x9201,11,0x030d);
      auto active=run;
      active.b.phase=Bridge::Notify;
      active.rx(0x2001,0x4001,11,0x0316);
      assert(!backoff.defer(active.b,active.m,start,run.t,0) && active.b.fault && !active.take());
      auto conflict=run;
      conflict.rx(0x9201,0x2001,6,0x030d,7);
      assert(conflict.b.fault==Bridge::AddressBusy && !backoff.defer(conflict.b,conflict.m,start,run.t,0));
      auto wrong=run;
      wrong.rx(0x2001,0x9201,21,0x030d,1);
      assert(!backoff.defer(wrong.b,wrong.m,start,run.t,0));
      run.rx(0x2001,0x4001,11,0x0316);
      assert(run.b.missedPoll && !run.take());
      auto paused=start;paused.paused=true;
      assert(!backoff.defer(run.b,run.m,paused,run.t,0));
      assert(backoff.defer(run.b,run.m,start,run.t,23456));
      if(!attempt) {
        assert(start.started && !backoff.interval && !run.b.answer.n && !run.take());
        continue;
      }
      assert(!start.started && !start.queries && run.b.gap.warming && !run.b.fault);
      const auto wait=backoff.interval;
      assert(attempt==1?(wait>=65000 && wait<=80000):attempt==2?
             (wait>=120000 && wait<=150000):(wait>=1800000 && wait<=1860000));
      run.t+=wait-1;
      assert(backoff.waiting(run.t) && !run.take());
      ++run.t;
      assert(!backoff.waiting(run.t) && !start.resume(run.b,run.m,run.t,81,true));
      for(int j=0;j<3;j++){run.rx(0x2001,0x4001,12,0x0305,12);run.gap();}
      assert(!start.resume(run.b,run.m,run.t,81,true));
      for(int j=0;j<2;j++){
        run.t+=2000;run.rx(0x2001,0x9201,11,0x030d);
        start.observe(run.t,true);run.gap();
      }
      assert(!start.resume(run.b,run.m,run.t,81,false));
      assert(!start.resume(run.b,run.m,run.t,5,true));
      assert(start.resume(run.b,run.m,run.t,81,true));
      backoff.activeSince=run.t;
      assert(!run.take() && !run.b.eligible(run.t) && !run.b.writes);
      run.rx(0x2001,0x9201,11,0x030d);run.t+=4;
      assert(run.b.take(run.m,run.t,4,run.out) && run.out.n==20);
      verifyEcho(run.out);
    }
    assert(backoff.count==5 && backoff.quickCount==1);
    puts("PASS P3c missed polls recover without reset, no replay, hub and gap required");
  }
  q.rx(0x2001,0x9201,11,0x0104);q.t+=4;
  assert(q.b.take(q.m,q.t,4,q.out) && q.out.n==133);verifyEcho(q.out);
  for(int i=0;i<4;i++) {
    q.t+=8500;
    q.rx(0x2001,0x9201,11,0x030d);q.t+=4;
    assert(q.b.take(q.m,q.t,4,q.out) && q.out.n==20);verifyEcho(q.out);
    q.rx(0x2001,0x4001,12,0x0305,12);q.gap();
    int reg=i%2?0x3b03:0x3b02;
    assert(q.take() && be16(q.out.b+9)==reg);verifyEcho(q.out);
    q.t+=44;q.rx(0x2001,0x9201,6,reg,i%2?150:29);
    assert(q.b.eligible(q.t)==(i==3) && !q.b.writes);
  }
  interruptedHeat(q);
  assert(q.b.allow(q.t,Bridge::operating));
  assert(q.b.queue(q.t,{0x201,0x12,centiC(69)}));
  auto lost=q;
  lost.b.tick(lost.m,lost.t,false);
  assert(lost.b.fault==Bridge::RadioLost && !lost.take() && !lost.b.writes);
  q.t+=800;q.gap();
  assert(q.take() && q.out.n==163 && q.out.b[7]==12);verifyEcho(q.out);
  puts("PASS P3c first join, saved recovery, accessory, loss during request, every echo byte and timeout");
}

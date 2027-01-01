#pragma once

// Simulate an incoming frame before an unsent SAM reply. Accept either
// outcome at the wall only through independent new readings.
static void interruptedHeat(Rig source) {
  for(int actual:{71,72}) {
    auto r=source;
    assert(r.b.allow(r.t,Bridge::operating));
    assert(r.b.queue(r.t,{0x201,0x12,centiC(71)}));
    r.t+=800;r.gap();
    assert(r.take() && r.out.b[7]==12 && r.out.b[23]==71);
    const unsigned writes=r.b.writes, verified=r.b.verified;
    if(actual==71)r.ack();
    r.rx(0x2001,0x9201,12,0x3b0e,1);
    assert(r.b.answer.n==14);
    AccessoryBoot boot;boot.started=true;
    PollRecovery delay;
    auto refused=r;
    refused.rx(0x2001,0x9201,21,0x3b0e,1);
    assert(!delay.defer(refused.b,refused.m,boot,r.t,0) && refused.b.fault);
    auto mode=r;mode.b.tx.rows=2;mode.b.command.attribute=0x1c;
    mode.rx(0x2001,0x4001,11,0x0316);
    assert(!delay.defer(mode.b,mode.m,boot,r.t,0) && mode.b.fault);
    auto other=r;other.rx(0x9201,0x2001,6,0x030d,7);
    assert(other.b.fault==Bridge::AddressBusy && !other.b.interruptedTarget);
    if(actual==71)r.rx(0x2001,0x4001,11,0x0316);
    else r.rx(0x2001,0x9201,6,0,-1);
    assert(r.b.interruptedTarget && r.b.droppedRow==0x3b0e && !r.take());
    assert(delay.defer(r.b,r.m,boot,r.t,0) && delay.interruptedTargets==1);
    assert(!r.b.command.cluster && !r.b.tx.rows && !r.b.pending && !r.b.answer.n);
    assert(!r.b.current(r.t).ok && !r.b.armed && !r.b.eligible(r.t));
    r.t+=64999;assert(delay.waiting(r.t) && !r.take());
    ++r.t;assert(!delay.waiting(r.t));
    for(int j=0;j<3;++j){r.rx(0x2001,0x4001,12,0x0305,12);r.gap();}
    for(int j=0;j<2;++j){
      r.t+=2000;r.rx(0x2001,0x9201,11,0x030d);boot.observe(r.t,true);r.gap();
    }
    assert(boot.resume(r.b,r.m,r.t,81,true));
    r.rx(0x2001,0x9201,11,0x0104);r.t+=4;assert(r.b.take(r.m,r.t,4,r.out));
    for(int j=0;j<4;++j){
      r.t+=8500;r.rx(0x2001,0x9201,11,0x030d);r.t+=4;
      assert(r.b.take(r.m,r.t,4,r.out) && r.out.b[7]==6);
      r.rx(0x2001,0x4001,12,0x0305,12);r.gap();
      int reg=j%2?0x3b03:0x3b02;
      assert(r.take() && r.out.b[7]==11 && r.b.pending==reg);
      r.t+=44;r.rx(0x2001,0x9201,6,reg,j%2?150:29,actual,78);
      assert(r.b.eligible(r.t)==(j==3) && r.b.writes==writes && r.b.verified==verified);
    }
    assert(r.b.current(r.t).heat==actual);
  }
  puts("PASS interrupted target, no replay, readback 71 or 72, refusal and mode interlocks");
}

// Reproduce the field signature: a complete 030D frame before a queued reply.
static void missedStatus(Rig r) {
  AccessoryBoot boot;boot.started=true;
  PollRecovery delay;
  const auto writes=r.b.writes, replies=r.b.answers;
  r.rx(0x2001,0x9201,11,0x030d);
  auto dirty=r;
  ++dirty.m.badCrc;dirty.b.tick(dirty.m,dirty.t,true);
  auto dirtyBoot=boot;PollRecovery slow;
  assert(slow.defer(dirty.b,dirty.m,dirtyBoot,dirty.t,0) && slow.interval==65000);
  assert(!slow.events[0].src && slow.events[0].cause==5 && slow.events[0].row==0x030d);
  r.t+=7;r.rx(0x4001,0x2001,6,0x030d,7);
  assert(delay.defer(r.b,r.m,boot,r.t,0) && !delay.waiting(r.t));
  const auto &e=delay.events[0];
  assert(e.src==0x4001 && e.dst==0x2001 && e.fn==6 && e.other==0x030d &&
    e.row==0x030d && e.elapsed==7 && e.cause==3 && !e.wait);
  assert(delay.quickCount==1 && delay.misses==1 && boot.started && !r.take());
  assert(!r.b.eligible(r.t) && !r.b.pending && !r.b.answer.n && !r.b.armed);
  r.t+=2000;r.rx(0x2001,0x9201,11,0x030d);r.t+=3;
  assert(r.b.take(r.m,r.t,3,r.out) && r.out.n==20 && r.b.answers==replies+1);
  assert(!r.take() && r.b.writes==writes);
  r.t+=3000;r.rx(0x2001,0x9201,11,0x030d);r.rx(0x4001,0x2001,6,0x030d,7);
  assert(delay.defer(r.b,r.m,boot,r.t,999) && delay.interval==65999 && !boot.started);
  assert(delay.quickCount==1 && delay.misses==2 && delay.events[1].wait==65999);
  puts("PASS isolated 030D overlap, header log, new request only, CRC and repeated misses back off");
}

// Exercise the real timeout, passive wait and startup sequence repeatedly.
// Only the clock and the incoming bus traffic come from the rig.
static void repeatedReadTimeouts(Rig r) {
  AccessoryBoot boot;
  boot.started=true;
  PollRecovery delay;
  const auto writes=r.b.writes;
  const auto verified=r.b.verified;
  missedStatus(r);
  const unsigned waits[]={0,80000,150000,1860000,1800000,0,65000};
  const unsigned jitter[]={0,15000,30000,60000,0,0,0};
  r.t=0xffff1000u; // First full wait crosses the millis() wrap.
  delay.activeSince=r.t;
  for(unsigned i=0;i<7;++i) {
    if(i==5)r.t+=1800000u;
    r.rx(0x2001,0x9201,11,0x0104);r.t+=4;
    assert(r.b.take(r.m,r.t,4,r.out) && r.out.b[7]==6);
    r.t+=8500;r.rx(0x2001,0x4001,12,0x0305,12);r.gap();
    assert(r.take() && r.out.b[7]==11 && r.b.pending==0x3b02);
    if(i%2) {
      r.t+=44;r.rx(0x2001,0x9201,6,0x3b02,29);
      r.t+=8500;r.rx(0x2001,0x4001,12,0x0305,12);r.gap();
      assert(r.take() && r.out.b[7]==11 && r.b.pending==0x3b03);
    }
    r.t+=600;r.b.tick(r.m,r.t,true);
    assert(r.b.fault==Bridge::Timeout && r.b.timeoutRow==(i%2?0x3b03:0x3b02));
    assert(delay.defer(r.b,r.m,boot,r.t,jitter[i]));
    assert(delay.readTimeouts==i+1 && delay.interval==waits[i]);
    const auto &e=delay.events[i%PollRecovery::capacity];
    assert(e.at==r.t && e.cause==8 && e.elapsed==600 && e.row==r.b.timeoutRow && !e.src);
    if(!waits[i]) {
      assert(boot.started && !delay.waiting(r.t) && !r.b.eligible(r.t) && !r.take());
      assert(r.b.profile==Bridge::Accessory && r.b.next==0x3b02 && !r.b.armed);
      continue;
    }
    r.t+=waits[i]-1;
    assert(delay.waiting(r.t) && !r.take() && !r.b.eligible(r.t));
    ++r.t;
    assert(!delay.waiting(r.t) && !boot.resume(r.b,r.m,r.t,81,true));
    for(int j=0;j<3;++j){r.rx(0x2001,0x4001,12,0x0305,12);r.gap();}
    for(int j=0;j<2;++j) {
      r.t+=2000;r.rx(0x2001,0x9201,11,0x030d);
      boot.observe(r.t,!r.b.gap.warming);r.gap();
    }
    assert(!boot.resume(r.b,r.m,r.t,10,true));
    assert(boot.resume(r.b,r.m,r.t,81,true));
    delay.activeSince=r.t;
    assert(!r.b.fault && !r.b.armed && !r.b.eligible(r.t) && !r.b.pending);
    assert(r.b.writes==writes && r.b.verified==verified && !r.b.command.cluster);
  }
  puts("PASS repeated 3B02/3B03 timeouts, clock wrap, cooldown escalation and decay without replay");
}

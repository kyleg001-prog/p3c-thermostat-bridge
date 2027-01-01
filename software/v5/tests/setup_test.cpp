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
#include "../firmware/ThermostatBus/SetupButton.h"

// Feed whole frames through the real stream parser. Match the application
// callback order so the monitor sees competing senders before activation.
static Rig *active;
static bool linked=true;
static void inject(Rig &r,unsigned src=0x1f01,unsigned dst=0x9201,unsigned reg=0x0104,bool corrupt=false){
  active=&r;
  r.m.onFrame=[](const uint8_t *p,uint32_t now){
    active->b.claimSetup(active->m,p,now,linked);
    active->b.observe(p,now);
  };
  uint8_t p[]={uint8_t(dst>>8),uint8_t(dst),uint8_t(src>>8),uint8_t(src),3,0,0,11,
               0,uint8_t(reg>>8),uint8_t(reg),0,0};
  auto c=crc(p,11);p[11]=c;p[12]=(c>>8)^corrupt;
  for(auto b:p)r.m.push(b,r.t);
  if(corrupt)r.m.gap(r.t);
  r.m.onFrame=nullptr;
  r.b.tick(r.m,r.t,linked);
}
static void silent(Rig &q){
  assert(q.b.profile==Bridge::Listen && !q.b.answer.n && !q.b.reads && !q.b.writes && !q.take());
}
static void buttonTests(){
  using p3c::PairingControl;
  auto run=[](PairingControl &control,uint32_t &t,bool low,unsigned duration){
    for(unsigned i=0;i<duration;i+=50){
      control.sample(t,low);t+=50;
    }
  };
  PairingControl seed;
  uint32_t t=0;
  run(seed,t,true,26000);
  run(seed,t,false,2500);
  assert(!seed.pending);
  for(auto duration:{50u,2950u,3000u,3050u,10000u,12000u,20000u,20050u,30000u}){
    auto c=seed;auto at=t;
    run(c,at,true,duration);assert(!c.pending);
    run(c,at,false,1000);assert(!c.pending);
    run(c,at,false,100);
    assert(c.pending==(duration>=3000 && duration<=20000));
    if(!c.pending)continue;
    Rig r;assert(c.due(r.b,r.m,81,true));
    assert(!c.due(r.b,r.m,79,true) && !c.due(r.b,r.m,81,false));
    r.b.installing=true;assert(!c.due(r.b,r.m,81,true));r.b.installing=false;
    r.b.pending=0x3b02;assert(!c.due(r.b,r.m,81,true));r.b.pending=0;
    r.b.answer.n=13;assert(!c.due(r.b,r.m,81,true));r.b.answer={};
    r.b.tx.rows=1;assert(!c.due(r.b,r.m,81,true));r.b.tx={};
    auto cancel=c;cancel.sample(at,true);assert(!cancel.pending);
    run(c,at,false,60100);assert(!c.pending);
  }
  // Measure the exact threshold independently of the 50 ms test step.
  for(auto ms:{2999u,3000u,3001u}){
    auto c=seed;auto at=t;
    run(c,at,true,2950);
    c.sample(t+ms,false);
    c.sample(t+ms+250,false);c.sample(t+ms+500,false);
    c.sample(t+ms+750,false);c.sample(t+ms+999,false);
    assert(!c.pending);
    c.sample(t+ms+1000,false);
    assert(c.pending==(ms>=3000u));
  }
  puts("PASS reset boundary 2999/3000/3001 ms and one-second release");
  for(auto last:{1450u,1500u}){
    auto c=seed;auto at=t;
    run(c,at,true,1500);run(c,at,false,100);run(c,at,true,last);
    run(c,at,false,1050);
    assert(c.button.bounces==1 && c.button.lastHold==1500+last);
    assert(c.pending==(last==1500));
  }
  {
    auto c=seed;auto at=t;
    run(c,at,true,2000);run(c,at,false,150);run(c,at,true,2000);
    run(c,at,false,1100);assert(!c.pending);
    for(int i=0;i<4;++i){run(c,at,true,650);run(c,at,false,100);}
    run(c,at,true,800);run(c,at,false,1100);assert(!c.pending);
    run(c,at,true,3050);run(c,at,false,50);run(c,at,true,50);
    run(c,at,false,1000);assert(!c.pending);
    run(c,at,false,100);assert(c.pending);
  }
  puts("PASS bouncing contact, release bounce, separated presses, cumulative gaps");
  auto stalled=seed;
  run(stalled,t,true,6000);t+=5000;
  run(stalled,t,false,2000);assert(!stalled.pending);
  PairingControl wrap;
  t=0xfffff000u;
  run(wrap,t,false,2000);run(wrap,t,true,3000);
  run(wrap,t,false,1200);assert(wrap.pending);
  puts("PASS jumper startup, short, long, release, stuck, stalled, wrap, pending expiry and bus lockouts");
}
int main(){
  buttonTests();
  Rig idle;inject(idle);silent(idle);
  Rig seed;
  using S=SamSetup;
  auto traffic=[](Rig &r,unsigned now){
    r.t=now;
    for(int i=0;i<3;i++){r.rx(0x2001,0x4001,12,0x0305,12);r.gap();}
  };
  for(bool joinedFirst:{false,true}){
    Rig r;r.b={};r.m={};r.t=5000;
    r.b.maintainSetup(r.m,joinedFirst);
    inject(r,0x1f01,0x4001);
    r.b.maintainSetup(r.m,true);
    assert(r.b.setupOpen && r.b.installing);
    traffic(r,150000);
    assert(!r.b.prepareSetup(r.m,r.t,81,true));
    inject(r);silent(r);
    assert(r.b.sam.last==S::Warmup);
    traffic(r,345000);
    assert(r.b.prepareSetup(r.m,r.t,81,true));
    inject(r);
    assert(r.b.take(r.m,r.t+4,4,r.out) && r.out.n==133 && !r.b.writes);
  }
  puts("PASS startup discovery before/after join, warmup miss, later directed retry");
  for(auto mode:{S::Registered,S::Cancelled}){
    Rig r;r.b.sam.mode=mode;r.b.maintainSetup(r.m,true);
    assert(!r.b.setupOpen && !r.b.prepareSetup(r.m,r.t,81,true));
    inject(r);silent(r);
  }
  Rig blocked;blocked.b.maintainSetup(blocked.m,false);
  inject(blocked);silent(blocked);
  assert(blocked.b.sam.last==S::Inhibited);
  Rig bare;bare.m={};bare.b.maintainSetup(bare.m,true);
  assert(!bare.b.prepareSetup(bare.m,bare.t,81,true));silent(bare);
  seed.b.maintainSetup(seed.m,true);
  assert(seed.b.setupOpen && !seed.b.prepared);
  assert(!seed.b.prepareSetup(seed.m,seed.t,81,false));
  assert(!seed.b.prepareSetup(seed.m,seed.t,5,true));
  auto early=seed;inject(early);silent(early);
  assert(seed.b.prepareSetup(seed.m,seed.t,81,true));
  silent(seed);
  for(unsigned delay:{600001u,86400000u,0xfffffff0u}){
    auto late=seed;
    traffic(late,late.t+delay);
    inject(late);
    assert(late.b.take(late.m,late.t+4,4,late.out) && late.out.n==133);
  }
  auto missing=seed;inject(missing,0x1f01,0x4001);
  missing.b.tick(missing.m,missing.t+3100,true);
  assert(missing.b.sam.last==S::NoProbe);
  puts("PASS saved setup, registration and cancellation, no ten-minute expiry, timer wrap");
  for(bool mixed:{true,false}){
    auto wall=seed;
    if(mixed){inject(wall,0x1f01,0x4001);wall.t+=100;}
    inject(wall,0x2001,0x9301);silent(wall);
    wall.t+=100;
    inject(wall,0x2001);
    assert(wall.b.sam.source==0x2001 && wall.b.sam.accepted==1);
    auto expired=wall;
    expired.t+=16;expired.b.tick(expired.m,expired.t,true);
    assert(!expired.b.fault && expired.b.sam.last==S::ReplyLost);
    silent(expired);
    assert(wall.b.take(wall.m,wall.t+4,4,wall.out));
    assert(wall.out.n==133 && crc(wall.out.b,wall.out.n)==0 &&
           be16(wall.out.b)==0x2001 && be16(wall.out.b+2)==0x9201 &&
           be16(wall.out.b+9)==0x0104 && wall.out.b[7]==6);
    wall.t+=3100;wall.b.tick(wall.m,wall.t,true);
    assert(wall.b.sam.last==S::None && wall.b.installing && !wall.take());
    wall.b.statusEcho(wall.t);assert(!wall.b.sam.echoes && !wall.b.armed);
    traffic(wall,wall.t+181000);
    assert(!wall.b.installing && !wall.b.sam.live && !wall.take());
    for(int i=0;i<2;i++){
      wall.t+=2000;inject(wall,0x2001,0x9201,0x030d);
      wall.t+=4;assert(wall.b.take(wall.m,wall.t,4,wall.out) && wall.out.n==20);
      wall.b.statusEcho(wall.t);
      assert(wall.b.sam.live==bool(i) && !wall.b.eligible(wall.t));
    }
    wall.gap();assert(wall.take() && wall.out.b[7]==11 && !wall.b.writes);
  }
  auto wrong=seed;inject(wrong,0x1f02);silent(wrong);
  assert(wrong.b.sam.last==S::WrongSource && wrong.b.sam.source==0x1f02);
  auto blockedWall=seed;linked=false;inject(blockedWall,0x2001);linked=true;
  blockedWall.b.tick(blockedWall.m,blockedWall.t+3100,true);
  assert(blockedWall.b.sam.last==S::NoLink);silent(blockedWall);
  auto unsolicited=seed;inject(unsolicited,0x2001,0x9201,0x030d);silent(unsolicited);
  auto conflictWall=seed;inject(conflictWall,0x9301,0x2001);inject(conflictWall,0x2001);silent(conflictWall);
  auto badWall=seed;inject(badWall,0x2001,0x9201,0x0104,true);inject(badWall,0x2001);silent(badWall);
  puts("PASS wall-only and mixed discovery, timed replies, conflicts, damage, link loss and no writes");
  auto other=seed;inject(other,0x1f01,0x9201,0x030d);silent(other);
  auto off=seed;linked=false;inject(off);silent(off);linked=true;
  auto bad=seed;inject(bad,0x1f01,0x9201,0x0104,true);
  assert(bad.m.badCrc && !bad.b.answer.n);
  inject(bad);silent(bad);
  for(unsigned peer:{0x9201,0x9301}){
    auto busy=seed;inject(busy,peer,0x1f01);inject(busy);silent(busy);
    assert(!busy.b.setupOpen && busy.m.samSource);
  }
  Rig q=seed;
  inject(q,0x1f01,0x9301);silent(q);
  q.t+=200;inject(q);
  assert(q.b.installing && !q.b.setupOpen && q.b.initialSearch && !q.b.eligible(q.t));
  assert(!q.b.take(q.m,q.t,0,q.out));
  auto expired=q;expired.t+=16;expired.b.tick(expired.m,expired.t,true);
  assert(!expired.b.fault && expired.b.sam.last==S::ReplyLost);
  silent(expired);
  expired.b.maintainSetup(expired.m,true);
  traffic(expired,expired.t+181000);
  assert(expired.b.prepareSetup(expired.m,expired.t,81,true));
  inject(expired);
  assert(expired.b.take(expired.m,expired.t+4,4,expired.out));
  auto conflict=q;inject(conflict,0x9201,0x1f01);
  assert(conflict.b.fault==Bridge::AddressBusy && !conflict.b.answer.n);
  q.t+=4;assert(q.b.take(q.m,q.t,4,q.out));
  assert(q.out.n==133 && crc(q.out.b,q.out.n)==0 && be16(q.out.b)==0x1f01 &&
         be16(q.out.b+2)==0x9201 && q.out.b[7]==6 && be16(q.out.b+9)==0x0104);
  assert(!memcmp(q.out.b+11,"SYSTEM ACCESS MODULE",20));
  auto failed=q;
  failed.t+=300000;failed.b.tick(failed.m,failed.t,true);
  assert(failed.b.abandonSearch(failed.m,failed.t));
  assert(failed.b.sam.last==S::NoStatus && !failed.b.armed && !failed.b.writes);
  failed.b.maintainSetup(failed.m,true);
  traffic(failed,failed.t+61000);
  assert(failed.b.prepareSetup(failed.m,failed.t,81,true));
  inject(failed);assert(failed.b.take(failed.m,failed.t+4,4,failed.out));
  assert(failed.out.n==133 && !failed.b.eligible(failed.t));
  auto lost=q;lost.b.stop(Bridge::Transport);
  assert(lost.b.sam.last==S::ReplyLost && !lost.b.sam.live);
  q.t+=170000;q.b.tick(q.m,q.t,true);
  assert(q.b.installing && !q.take() && !q.b.eligible(q.t));
  q.t+=11000;
  for(int i=0;i<3;i++){q.rx(0x2001,0x4001,12,0x0305,12);q.gap();}
  assert(!q.b.installing && q.b.gap.open(q.m,q.t,81) && !q.take());
  for(int i=0;i<2;i++){
    q.t+=2000;inject(q,0x2001,0x9201,0x030d);
    q.t+=4;assert(q.b.take(q.m,q.t,4,q.out) && q.out.n==20 && q.out.b[7]==6);
    assert(!q.b.canPoll(q.t) && !q.b.sam.live);
    q.b.statusEcho(q.t);
    q.b.statusEcho(q.t+10);
    assert(!q.b.eligible(q.t) && q.b.canPoll(q.t)==bool(i));
    assert(q.b.sam.live==bool(i));
    assert(q.b.sam.mode==(i?S::Registered:S::Pending));
  }
  q.gap();assert(q.take() && q.out.b[7]==11 && be16(q.out.b+9)==0x3b02);
  assert(!q.b.writes && !q.b.armed);
  puts("PASS SAM preflight, discovery, conflict, loss, CRC, hub loss, hold and normal polling");
}
